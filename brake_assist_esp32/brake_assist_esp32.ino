/*
 * Mechanical Emergency Brake Assist System for Cars When Engine is OFF
 * ESP32 Firmware + Embedded Responsive Control Website
 *
 * Features:
 *  - Controls 2 DC motors via dual H-bridge motor driver (L298N / L293D / TB6612FNG)
 *  - Controls 1 Servo motor for mechanical emergency brake assist (fixed configurable angles)
 *  - 3 Status LEDs (discrete R/G/B or common-cathode / common-anode RGB LED):
 *      * Blue  LED: Blinks while searching / disconnected from Wi-Fi; solid ON when connected
 *      * Case 1 (Engine ON):                   Green solid ON, Red OFF
 *      * Case 2 (Engine OFF, Assist OFF):      Red solid ON, Green OFF
 *      * Case 3 (Engine OFF, Assist ON):       Red & Green blink alternately (one after the other)
 *  - Buzzer:
 *      * Engine running sound in Case 1 (idle hum + higher pitch when moving)
 *      * Short emergency double-beep when braking immediately in Case 3
 *  - Braking behavior:
 *      * Case 1 (Engine ON):                   Immediate stop
 *      * Case 2 (Engine OFF, Assist OFF):      Delayed stop (1-2 sec coast/ramp down)
 *      * Case 3 (Engine OFF, Assist ON):       Immediate hard stop + Servo rotates to brake angle
 *  - Zero external libraries required! Compiles on ESP32 Arduino Core 2.x and 3.x.
 *
 * SAFETY NOTE:
 *  This code is for an educational/bench prototype demonstration only.
 *  Actual automotive braking systems require formal engineering validation and safety testing.
 */

#include <WiFi.h>
#include <WebServer.h>

// ============================================================================
// 1. USER CONFIGURATION (Adjust pins, Wi-Fi, servo angles & options here)
// ============================================================================

// --- Wi-Fi Configuration ---
const char* WIFI_SSID     = "YOUR_WIFI_SSID";      // Replace with your Wi-Fi / hotspot name
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";  // Replace with your Wi-Fi password

// --- Optional Fixed / Personal IP Address (for router Wi-Fi / STA mode) ---
// Set USE_STATIC_IP = true and match your router subnet to keep a fixed personal IP.
const bool USE_STATIC_IP = false;
IPAddress  STATIC_IP(192, 168, 1, 184);
IPAddress  GATEWAY(192, 168, 1, 1);
IPAddress  SUBNET(255, 255, 255, 0);

// If true, ESP32 also starts its own fallback hotspot if router Wi-Fi fails after timeout.
const bool  ENABLE_AP_FALLBACK = true;
const char* AP_SSID            = "BrakeAssist-ESP32";
const char* AP_PASSWORD        = "12345678";       // Min 8 chars
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 12000;

// --- Motor Driver Pins (L298N / Dual H-Bridge) ---
// If using a driver without separate ENA/ENB PWM pins, leave jumpers on or ignore those pins.
const bool USE_ENABLE_PWM_PINS = true;
const int  MOTOR_ENA_PIN = 25;   // Left motor speed (PWM)
const int  MOTOR_IN1_PIN = 26;   // Left motor direction A
const int  MOTOR_IN2_PIN = 27;   // Left motor direction B
const int  MOTOR_IN3_PIN = 14;   // Right motor direction A
const int  MOTOR_IN4_PIN = 32;   // Right motor direction B
const int  MOTOR_ENB_PIN = 33;   // Right motor speed (PWM)

// --- Servo Motor Configuration (Mechanical Brake Assist Actuator) ---
const int SERVO_PIN         = 13;
const int SERVO_MIN_US      = 500;    // Pulse width for 0 deg (microseconds)
const int SERVO_MAX_US      = 2500;   // Pulse width for 180 deg (microseconds)
int       servoRestAngle    = 0;      // Released / no-brake angle (degrees, 0-180)
int       servoBrakeAngle   = 90;     // Brake engaged angle (degrees, 0-180)
const bool SERVO_ON_CASE1_STOP = false; // Set true if you also want servo to move on Case 1 stop

// --- LED Pins (Blue = Wi-Fi, Red & Green = Engine / Brake Assist Mode) ---
const int  LED_RED_PIN      = 18;
const int  LED_GREEN_PIN    = 19;
const int  LED_BLUE_PIN     = 21;
const bool RGB_COMMON_ANODE = false;  // false = 3 separate LEDs or common-cathode RGB
                                      // true  = common-anode RGB (active LOW)

// --- Buzzer Configuration ---
const int  BUZZER_PIN        = 23;
const bool BUZZER_IS_PASSIVE = true;  // true  = passive buzzer (variable pitch engine sound)
                                      // false = active buzzer (fixed beep pulse)

// --- Default Timing & Speed ---
int           motorSpeed            = 210;   // Default PWM duty (0-255)
unsigned long unassistedStopDelayMs = 1800;  // Case 2 stop delay in ms (1000-2500 typical)
unsigned long case3BlinkIntervalMs  = 350;   // Case 3 Red <-> Green alternating blink interval (ms)
const unsigned long WIFI_BLINK_MS   = 250;   // Blue LED blink interval when searching/disconnected
const unsigned long HARD_BRAKE_MS   = 200;   // Active dynamic H-bridge brake pulse duration

// --- LEDC Channel Assignments (Used on ESP32 Arduino Core 2.x only) ---
const int CH_MOTOR_A = 0;  // Timer 0 (1000 Hz, 8-bit)
const int CH_MOTOR_B = 1;  // Timer 0 (1000 Hz, 8-bit)
const int CH_SERVO   = 2;  // Timer 1 (50 Hz, 14-bit)
const int CH_BUZZER  = 4;  // Timer 2 (variable tone)

// ============================================================================
// 2. CROSS-VERSION ESP32 LEDC PWM HELPERS (Core 2.x & Core 3.x Compatible)
// ============================================================================

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  #define ESP32_CORE_V3 1
#else
  #define ESP32_CORE_V3 0
#endif

void pwmAttach(int pin, int channel, uint32_t freq, uint8_t resolution) {
#if ESP32_CORE_V3
  (void)channel;
  ledcAttach(pin, freq, resolution);
#else
  ledcSetup(channel, freq, resolution);
  ledcAttachPin(pin, channel);
#endif
}

void pwmWrite(int pin, int channel, uint32_t duty) {
#if ESP32_CORE_V3
  (void)channel;
  ledcWrite(pin, duty);
#else
  ledcWrite(channel, duty);
#endif
}

void buzzerTone(uint32_t freqHz) {
  if (BUZZER_IS_PASSIVE) {
#if ESP32_CORE_V3
    ledcWriteTone(BUZZER_PIN, freqHz);
#else
    ledcWriteTone(CH_BUZZER, freqHz);
#endif
  } else {
    digitalWrite(BUZZER_PIN, freqHz > 0 ? HIGH : LOW);
  }
}

// ============================================================================
// 3. SYSTEM STATE & GLOBAL OBJECTS
// ============================================================================

WebServer server(80);

enum DriveCmd { CMD_STOP, CMD_FWD, CMD_BACK, CMD_LEFT, CMD_RIGHT };

bool     engineOn        = true;    // Starts in Case 1 (Engine ON)
bool     brakeAssistOn   = false;   // When engineOn == false: false = Case 2, true = Case 3
DriveCmd currentCmd      = CMD_STOP;
DriveCmd lastMoveCmd     = CMD_FWD;

bool          delayedStopping  = false;
unsigned long delayedStopStart = 0;

bool          hardBraking      = false;
unsigned long hardBrakeStart   = 0;

int  currentServoAngle = 0;
bool brakeServoEngaged = false;

// LED blink timers & mirrored states (sent to website UI)
unsigned long lastWifiBlinkMs   = 0;
bool          wifiBlinkState    = false;
unsigned long lastCase3BlinkMs  = 0;
bool          case3BlinkPhase   = false; // false = Red ON / Green OFF, true = Red OFF / Green ON

bool ledRedState   = false;
bool ledGreenState = false;
bool ledBlueState  = false;

// Wi-Fi reconnect tracking
bool          apFallbackActive  = false;
unsigned long lastWifiCheckMs   = 0;

// Buzzer state machine
unsigned long lastEnginePulseMs = 0;
bool          enginePulseHigh   = false;
bool          alertBeepActive   = false;
unsigned long alertBeepStartMs  = 0;
String        buzzerModeLabel   = "ENGINE HUM";

// Event log metadata for website display
String        lastEventText     = "System booted in Case 1 (Engine ON)";
unsigned long lastEventId       = 1;

// ============================================================================
// 4. HARDWARE OUTPUT HELPERS
// ============================================================================

void writeLedPin(int pin, bool on) {
  if (RGB_COMMON_ANODE) {
    digitalWrite(pin, on ? LOW : HIGH);
  } else {
    digitalWrite(pin, on ? HIGH : LOW);
  }
}

void setServoAngle(int angleDeg) {
  angleDeg = constrain(angleDeg, 0, 180);
  currentServoAngle = angleDeg;
  uint32_t pulseUs = SERVO_MIN_US + (uint32_t)angleDeg * (SERVO_MAX_US - SERVO_MIN_US) / 180UL;
  // 50 Hz = 20,000 us period, 14-bit resolution = 16,383 max duty
  uint32_t duty = (pulseUs * 16383UL) / 20000UL;
  pwmWrite(SERVO_PIN, CH_SERVO, duty);
}

void applyRawMotorOutputs(int in1, int in2, int in3, int in4, int pwmDuty) {
  digitalWrite(MOTOR_IN1_PIN, in1);
  digitalWrite(MOTOR_IN2_PIN, in2);
  digitalWrite(MOTOR_IN3_PIN, in3);
  digitalWrite(MOTOR_IN4_PIN, in4);
  if (USE_ENABLE_PWM_PINS) {
    int duty = constrain(pwmDuty, 0, 255);
    pwmWrite(MOTOR_ENA_PIN, CH_MOTOR_A, duty);
    pwmWrite(MOTOR_ENB_PIN, CH_MOTOR_B, duty);
  }
}

void driveMotorsDirection(DriveCmd cmd, int pwmDuty) {
  switch (cmd) {
    case CMD_FWD:
      applyRawMotorOutputs(HIGH, LOW, HIGH, LOW, pwmDuty);
      break;
    case CMD_BACK:
      applyRawMotorOutputs(LOW, HIGH, LOW, HIGH, pwmDuty);
      break;
    case CMD_LEFT:
      applyRawMotorOutputs(LOW, HIGH, HIGH, LOW, pwmDuty);
      break;
    case CMD_RIGHT:
      applyRawMotorOutputs(HIGH, LOW, LOW, HIGH, pwmDuty);
      break;
    case CMD_STOP:
    default:
      applyRawMotorOutputs(LOW, LOW, LOW, LOW, 0);
      break;
  }
}

void motorsCoastOff() {
  applyRawMotorOutputs(LOW, LOW, LOW, LOW, 0);
}

void motorsHardBrake() {
  // Active H-bridge dynamic brake (shorts motor windings briefly)
  applyRawMotorOutputs(HIGH, HIGH, HIGH, HIGH, 255);
  hardBraking    = true;
  hardBrakeStart = millis();
}

void logEvent(const String& msg) {
  lastEventText = msg;
  lastEventId++;
  Serial.println("[EVENT] " + msg);
}

void triggerEmergencyBeep() {
  alertBeepActive  = true;
  alertBeepStartMs = millis();
}

// Returns 1, 2, or 3
int getActiveCase() {
  if (engineOn) return 1;
  return brakeAssistOn ? 3 : 2;
}

const char* driveCmdToString(DriveCmd cmd) {
  switch (cmd) {
    case CMD_FWD:   return "fwd";
    case CMD_BACK:  return "back";
    case CMD_LEFT:  return "left";
    case CMD_RIGHT: return "right";
    default:        return "stop";
  }
}

// ============================================================================
// 5. CORE CONTROL LOGIC (Cases 1, 2, 3)
// ============================================================================

void executeMoveCommand(DriveCmd cmd) {
  delayedStopping = false;
  hardBraking     = false;

  // Release brake assist servo automatically when driving again
  if (brakeServoEngaged || currentServoAngle != servoRestAngle) {
    setServoAngle(servoRestAngle);
    brakeServoEngaged = false;
  }

  currentCmd  = cmd;
  lastMoveCmd = cmd;
  driveMotorsDirection(cmd, motorSpeed);

  String dirLabel = String(driveCmdToString(cmd));
  dirLabel.toUpperCase();
  logEvent("Case " + String(getActiveCase()) + ": Driving " + dirLabel + " (PWM " + String(motorSpeed) + ")");
}

void executeStopCommand() {
  int activeCase = getActiveCase();

  if (activeCase == 1) {
    // CASE 1: Engine ON -> Normal immediate stop
    delayedStopping = false;
    currentCmd      = CMD_STOP;
    motorsHardBrake();
    if (SERVO_ON_CASE1_STOP) {
      setServoAngle(servoBrakeAngle);
      brakeServoEngaged = true;
    } else {
      setServoAngle(servoRestAngle);
      brakeServoEngaged = false;
    }
    logEvent("Case 1 Stop: Immediate stop (Engine ON booster active)");
  }
  else if (activeCase == 2) {
    // CASE 2: Engine OFF, Brake Assist OFF -> DELAYED stop (1-2 sec coast/ramp)
    if (currentCmd != CMD_STOP && !delayedStopping) {
      delayedStopping  = true;
      delayedStopStart = millis();
      currentCmd       = CMD_STOP;
      setServoAngle(servoRestAngle);
      brakeServoEngaged = false;
      float sec = unassistedStopDelayMs / 1000.0f;
      logEvent("Case 2 Stop: DELAYED " + String(sec, 2) + " s (Engine OFF, No Assist!)");
    } else if (currentCmd == CMD_STOP && !delayedStopping) {
      // Already stopped
      motorsCoastOff();
      logEvent("Case 2: Vehicle already stopped (No Assist)");
    }
  }
  else {
    // CASE 3: Engine OFF, Brake Assist ON -> IMMEDIATE stop + SERVO engages + Emergency Beep
    delayedStopping   = false;
    currentCmd        = CMD_STOP;
    motorsHardBrake();
    setServoAngle(servoBrakeAngle);
    brakeServoEngaged = true;
    triggerEmergencyBeep();
    logEvent("Case 3 Stop: IMMEDIATE STOP! Servo " + String(servoRestAngle) + " deg -> " + String(servoBrakeAngle) + " deg");
  }
}

void setSystemMode(bool newEngineOn, bool newAssistOn) {
  int prevCase = getActiveCase();
  engineOn      = newEngineOn;
  brakeAssistOn = newAssistOn;
  int newCase   = getActiveCase();

  if (newCase == 1) {
    // Switching to Engine ON clears any pending Case 2 coast if desired, releases brake servo
    if (brakeServoEngaged) {
      setServoAngle(servoRestAngle);
      brakeServoEngaged = false;
    }
    if (delayedStopping) {
      delayedStopping = false;
      motorsHardBrake();
    }
    if (prevCase != 1) logEvent("Switched to Case 1: Engine ON (Green LED + Engine Sound)");
  }
  else if (newCase == 2) {
    if (brakeServoEngaged) {
      setServoAngle(servoRestAngle);
      brakeServoEngaged = false;
    }
    if (prevCase != 2) logEvent("Switched to Case 2: Engine OFF, Brake Assist OFF (Red LED)");
  }
  else if (newCase == 3) {
    case3BlinkPhase  = false;
    lastCase3BlinkMs = millis();
    // If Assist is activated MID delayed-stop from Case 2, engage emergency brake immediately!
    if (delayedStopping) {
      delayedStopping = false;
      motorsHardBrake();
      setServoAngle(servoBrakeAngle);
      brakeServoEngaged = true;
      triggerEmergencyBeep();
      logEvent("Emergency Assist OVERRIDE! Immediate Stop + Servo " + String(servoBrakeAngle) + " deg");
    } else if (prevCase != 3) {
      logEvent("Switched to Case 3: Engine OFF, Brake Assist ON (Red/Green Alternating)");
    }
  }
}

// ============================================================================
// 6. NON-BLOCKING UPDATE LOOPS (Motors, LEDs, Buzzer, Wi-Fi)
// ============================================================================

void updateMotors() {
  unsigned long now = millis();

  // Case 2 delayed stop ramp-down (simulates reduced braking force without booster)
  if (delayedStopping) {
    unsigned long elapsed = now - delayedStopStart;
    if (elapsed >= unassistedStopDelayMs) {
      delayedStopping = false;
      motorsCoastOff();
      logEvent("Case 2: Vehicle finally stopped after " + String(unassistedStopDelayMs / 1000.0f, 2) + " s");
    } else {
      // Smoothly ramp PWM down from motorSpeed -> minimum rolling speed -> 0
      float remainingRatio = 1.0f - ((float)elapsed / (float)unassistedStopDelayMs);
      int rampPwm = (int)(motorSpeed * remainingRatio);
      if (rampPwm < 70 && remainingRatio > 0.15f) rampPwm = 70; // Keep wheels visibly coasting
      driveMotorsDirection(lastMoveCmd, rampPwm);
    }
  }

  // Release active dynamic brake pulse after HARD_BRAKE_MS to prevent driver heating
  if (hardBraking && (now - hardBrakeStart >= HARD_BRAKE_MS)) {
    hardBraking = false;
    motorsCoastOff();
  }
}

void updateLEDs() {
  unsigned long now = millis();

  // --- BLUE LED: Wi-Fi status ---
  bool wifiConnected = (WiFi.status() == WL_CONNECTED) ||
                       (apFallbackActive && WiFi.softAPgetStationNum() > 0);
  if (wifiConnected) {
    ledBlueState = true;
  } else {
    if (now - lastWifiBlinkMs >= WIFI_BLINK_MS) {
      lastWifiBlinkMs = now;
      wifiBlinkState  = !wifiBlinkState;
    }
    ledBlueState = wifiBlinkState;
  }

  // --- RED & GREEN LEDs: Operating Case ---
  int activeCase = getActiveCase();
  if (activeCase == 1) {
    // Case 1: Engine ON -> Green solid ON, Red OFF
    ledGreenState = true;
    ledRedState   = false;
  }
  else if (activeCase == 2) {
    // Case 2: Engine OFF, No Assist -> Red solid ON, Green OFF
    ledRedState   = true;
    ledGreenState = false;
  }
  else {
    // Case 3: Engine OFF, Assist ON -> Red & Green blink alternately, one after the other
    if (now - lastCase3BlinkMs >= case3BlinkIntervalMs) {
      lastCase3BlinkMs = now;
      case3BlinkPhase  = !case3BlinkPhase;
    }
    ledRedState   = !case3BlinkPhase;
    ledGreenState =  case3BlinkPhase;
  }

  writeLedPin(LED_BLUE_PIN,  ledBlueState);
  writeLedPin(LED_RED_PIN,   ledRedState);
  writeLedPin(LED_GREEN_PIN, ledGreenState);
}

void updateBuzzer() {
  unsigned long now = millis();

  // Priority 1: Emergency brake alert double-beep (Case 3 immediate stop)
  if (alertBeepActive) {
    unsigned long elapsed = now - alertBeepStartMs;
    buzzerModeLabel = "EMERGENCY BEEP";
    if (elapsed < 120) {
      buzzerTone(BUZZER_IS_PASSIVE ? 1800 : 1);
    } else if (elapsed < 200) {
      buzzerTone(0);
    } else if (elapsed < 380) {
      buzzerTone(BUZZER_IS_PASSIVE ? 2200 : 1);
    } else {
      buzzerTone(0);
      alertBeepActive = false;
    }
    return;
  }

  // Priority 2: Engine running sound (Case 1)
  if (engineOn) {
    bool isMoving = (currentCmd != CMD_STOP);
    if (BUZZER_IS_PASSIVE) {
      // Rhythmic low-frequency engine rumble that rises in pitch while moving
      unsigned long periodMs = isMoving ? 55 : 110;
      if (now - lastEnginePulseMs >= periodMs) {
        lastEnginePulseMs = now;
        enginePulseHigh   = !enginePulseHigh;
      }
      uint32_t baseFreq = isMoving ? (135 + (motorSpeed * 75) / 255) : 85;
      uint32_t freq     = enginePulseHigh ? (baseFreq + 22) : baseFreq;
      buzzerTone(freq);
    } else {
      // Active buzzer fallback: gentle rhythmic pulse while engine is ON
      unsigned long interval = isMoving ? 180 : 650;
      unsigned long onDur    = isMoving ? 70  : 40;
      buzzerTone((now % interval) < onDur ? 1 : 0);
    }
    buzzerModeLabel = isMoving ? "ENGINE REV" : "ENGINE IDLE";
  }
  // Priority 3: Case 2 (Engine OFF, No Assist) -> Short warning beep while moving / coasting
  else if (getActiveCase() == 2) {
    bool isMoving = (currentCmd != CMD_STOP) || delayedStopping;
    if (isMoving) {
      bool beepOn = (now % 480) < 70;  // Short 70 ms beep every 480 ms
      buzzerTone(beepOn ? (BUZZER_IS_PASSIVE ? 920 : 1) : 0);
      buzzerModeLabel = delayedStopping ? "COAST BEEP" : "SHORT BEEP";
    } else {
      buzzerTone(0);
      buzzerModeLabel = "SILENT";
    }
  }
  // Priority 4: Case 3 (Engine OFF, Assist ON) -> Long beep while moving
  else {
    bool isMoving = (currentCmd != CMD_STOP);
    if (isMoving) {
      bool beepOn = (now % 450) < 200; // Long 200 ms beep every 450 ms
      buzzerTone(beepOn ? (BUZZER_IS_PASSIVE ? 1280 : 1) : 0);
      buzzerModeLabel = "LONG BEEP";
    } else {
      buzzerTone(0);
      buzzerModeLabel = "SILENT";
    }
  }
}

void updateWiFi() {
  unsigned long now = millis();
  if (now - lastWifiCheckMs < 5000) return;
  lastWifiCheckMs = now;

  if (!apFallbackActive && WiFi.status() != WL_CONNECTED) {
    Serial.println("[WiFi] Disconnected — attempting reconnect...");
    WiFi.reconnect();
  }
}

void setupWiFi() {
  Serial.println("\n[WiFi] Connecting to: " + String(WIFI_SSID));
  WiFi.mode(WIFI_STA);
  if (USE_STATIC_IP) {
    if (!WiFi.config(STATIC_IP, GATEWAY, SUBNET)) {
      Serial.println("[WiFi] Static IP config failed, falling back to DHCP.");
    } else {
      Serial.print("[WiFi] Using fixed personal IP: ");
      Serial.println(STATIC_IP);
    }
  }
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startAttempt < WIFI_CONNECT_TIMEOUT_MS)) {
    updateLEDs();  // Keeps Blue LED blinking while searching!
    delay(20);
  }

  if (WiFi.status() == WL_CONNECTED) {
    apFallbackActive = false;
    Serial.println("[WiFi] Connected!");
    Serial.print("[WiFi] Open Dashboard at: http://");
    Serial.println(WiFi.localIP());
  } else if (ENABLE_AP_FALLBACK) {
    apFallbackActive = true;
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    Serial.println("[WiFi] Router not found. Started Fallback Hotspot:");
    Serial.println("[WiFi] SSID: " + String(AP_SSID) + " | Pass: " + String(AP_PASSWORD));
    Serial.print("[WiFi] Open Dashboard at: http://");
    Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("[WiFi] Not connected. Will keep retrying (Blue LED blinking).");
  }
}

// ============================================================================
// 7. EMBEDDED RESPONSIVE WEB DASHBOARD (Stored in PROGMEM)
// ============================================================================

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Emergency Brake Assist — ESP32</title>
<style>
:root{
  --bg:#f4f7fb;--card:#ffffff;--card2:#f1f5f9;--border:#cbd5e1;
  --text:#0f172a;--muted:#52637d;--red:#dc2626;--green:#16a34a;
  --blue:#2563eb;--amber:#d97706;--radius:16px;
}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent;user-select:none}
body{margin:0;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;background:var(--bg);color:var(--text);padding:14px;display:flex;justify-content:center}
.app{width:100%;max-width:520px;display:flex;flex-direction:column;gap:12px}
.card{background:var(--card);border:1px solid var(--border);border-radius:var(--radius);padding:14px;box-shadow:0 4px 14px rgba(15,23,42,.06)}
header{display:flex;justify-content:space-between;align-items:center;gap:10px}
h1{font-size:1.05rem;margin:0;font-weight:800;letter-spacing:.1px;color:#0f172a}
.sub{font-size:.73rem;color:var(--muted);margin-top:2px}
.wifi-pill{display:flex;align-items:center;gap:6px;background:var(--card2);border:1px solid var(--border);padding:5px 10px;border-radius:999px;font-size:.72rem;font-weight:700;white-space:nowrap;color:#0f172a}
.sig-banner{display:flex;align-items:center;justify-content:space-between;gap:10px;padding:12px 14px;border-radius:14px;border:2px solid var(--border);background:var(--card);font-weight:800;letter-spacing:.4px}
.sig-banner.ok{border-color:#16a34a;background:#ecfdf5;color:#15803d}
.sig-banner.wait{border-color:#d97706;background:#fffbeb;color:#b45309}
.sig-banner.off{border-color:#dc2626;background:#fef2f2;color:#b91c1c}
.sig-big{font-size:1rem;display:flex;align-items:center;gap:9px}
.sig-ip{font-size:.78rem;background:#0f172a;padding:4px 9px;border-radius:8px;color:#fff;font-weight:700}
.dot{width:10px;height:10px;border-radius:50%;background:#cbd5e1;border:1px solid rgba(15,23,42,.15);transition:.15s}
.dot.blue-on{background:var(--blue);box-shadow:0 0 9px rgba(37,99,235,.75)}
.dot.red-on{background:var(--red);box-shadow:0 0 10px rgba(220,38,38,.75)}
.dot.green-on{background:var(--green);box-shadow:0 0 10px rgba(22,163,74,.75)}
.status-grid{display:grid;grid-template-columns:1fr auto;gap:12px;align-items:center}
.case-badge{display:inline-block;padding:5px 11px;border-radius:8px;font-size:.78rem;font-weight:800;letter-spacing:.3px;margin-bottom:8px}
.c1{background:#dcfce7;color:#15803d;border:1px solid #16a34a}
.c2{background:#fee2e2;color:#b91c1c;border:1px solid #dc2626}
.c3{background:#fef3c7;color:#b45309;border:1px solid #d97706}
.leds{display:flex;gap:14px;align-items:center;margin-top:2px}
.led-item{display:flex;align-items:center;gap:6px;font-size:.72rem;color:#475569;font-weight:700}
.meta-row{display:flex;gap:8px;flex-wrap:wrap;margin-top:9px;font-size:.73rem;color:var(--muted)}
.chip{background:var(--card2);border:1px solid var(--border);border-radius:8px;padding:3px 8px;color:var(--text);font-weight:700}
.servo-box{width:108px;text-align:center;background:#f8fafc;border:1px solid var(--border);border-radius:12px;padding:8px 6px}
.servo-lbl{font-size:.66rem;color:var(--muted);text-transform:uppercase;letter-spacing:.4px;font-weight:700}
.servo-deg{font-size:.98rem;font-weight:800;margin-top:2px;color:#0f172a}
.sec-title{font-size:.74rem;text-transform:uppercase;letter-spacing:.6px;color:#475569;margin:0 0 10px;font-weight:800}
.toggles{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.tgl{border:1.5px solid var(--border);background:#f8fafc;color:var(--text);border-radius:12px;padding:12px 10px;cursor:pointer;text-align:left;transition:.15s;font-family:inherit}
.tgl small{display:block;font-size:.68rem;color:var(--muted);margin-bottom:3px;font-weight:700}
.tgl strong{font-size:.95rem;font-weight:800}
.tgl.on-green{background:#dcfce7;border-color:#16a34a;color:#14532d}
.tgl.on-red{background:#fee2e2;border-color:#dc2626;color:#7f1d1d}
.tgl.on-amber{background:#fef3c7;border-color:#d97706;color:#78350f}
.quick{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:10px}
.qbtn{border:1.5px solid var(--border);background:#f8fafc;color:#475569;border-radius:10px;padding:8px 4px;font-size:.72rem;font-weight:750;cursor:pointer;font-family:inherit}
.qbtn.active{color:#1d4ed8;border-color:#2563eb;background:#dbeafe}
.dpad{display:grid;grid-template-columns:repeat(3,1fr);grid-template-rows:repeat(3,64px);gap:9px;max-width:300px;margin:4px auto 12px}
.dbtn{border:1.5px solid var(--border);background:linear-gradient(180deg,#fff,#f1f5f9);color:#0f172a;border-radius:14px;font-size:.82rem;font-weight:800;cursor:pointer;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:2px;font-family:inherit;touch-action:manipulation;box-shadow:0 3px 8px rgba(15,23,42,.08)}
.dbtn:active,.dbtn.active{transform:scale(.96);border-color:#2563eb;background:#dbeafe;color:#1e3a8a}
.dbtn .arr{font-size:1.25rem;line-height:1}
.stop-btn{background:linear-gradient(145deg,#ef4444,#b91c1c);border-color:#991b1b;color:#fff;font-size:.88rem;box-shadow:0 4px 14px rgba(220,38,38,.3)}
.stop-btn:active{background:#991b1b}
.drive-opts{display:flex;justify-content:space-between;align-items:center;gap:10px;font-size:.76rem;color:var(--muted);margin-bottom:8px}
.range-row{display:flex;align-items:center;gap:10px;font-size:.76rem}
input[type=range]{flex:1;accent-color:var(--blue)}
.delay-banner{display:none;margin-top:8px;padding:8px 10px;border-radius:10px;background:#fee2e2;border:1.5px solid #dc2626;color:#991b1b;font-size:.78rem;font-weight:800;text-align:center}
.delay-banner.show{display:block}
.log{font-size:.76rem;color:#1e293b;background:#f8fafc;border:1px solid var(--border);border-radius:10px;padding:9px 11px;min-height:36px;line-height:1.35}
details summary{cursor:pointer;font-size:.78rem;font-weight:800;color:#475569;list-style:none}
details summary::-webkit-details-marker{display:none}
.cfg-grid{display:grid;grid-template-columns:1fr 1fr;gap:9px;margin-top:11px}
.field label{display:block;font-size:.69rem;color:#475569;margin-bottom:4px;font-weight:700}
.field input{width:100%;padding:7px 9px;border-radius:8px;border:1px solid var(--border);background:#fff;color:#0f172a;font-size:.85rem;user-select:text}
.cfg-actions{display:flex;gap:8px;margin-top:10px}
.sbtn{flex:1;padding:8px 10px;border-radius:9px;border:1px solid var(--border);background:#f8fafc;color:#0f172a;font-size:.76rem;font-weight:750;cursor:pointer;font-family:inherit}
.sbtn.pri{background:var(--blue);border-color:#1d4ed8;color:#fff}
.note{text-align:center;font-size:.68rem;color:var(--muted);padding-bottom:6px}
</style>
</head>
<body>
<div class="app">

  <div id="sigBanner" class="sig-banner wait">
    <div class="sig-big"><span id="sigDot" class="dot"></span><span id="sigBigTxt">ESP32 SIGNAL: SEARCHING...</span></div>
    <div id="sigIpTxt" class="sig-ip">IP: --</div>
  </div>

  <div class="card">
    <header>
      <div>
        <h1>Emergency Brake Assist</h1>
        <div class="sub">ESP32 Engine-OFF Braking Prototype</div>
      </div>
      <div class="wifi-pill">
        <span id="wifiDot" class="dot"></span>
        <span id="wifiTxt">Wi-Fi</span>
      </div>
    </header>
  </div>

  <div class="card">
    <div class="status-grid">
      <div>
        <div id="caseBadge" class="case-badge c1">CASE 1: ENGINE ON</div>
        <div class="leds">
          <div class="led-item"><span id="ledRed" class="dot"></span>RED</div>
          <div class="led-item"><span id="ledGreen" class="dot"></span>GREEN</div>
          <div class="led-item"><span id="ledBlue" class="dot"></span>BLUE</div>
        </div>
        <div class="meta-row">
          <span class="chip">Buzzer: <span id="buzTxt">ENGINE IDLE</span></span>
          <span class="chip">Drive: <span id="drvTxt">STOP</span></span>
        </div>
      </div>
      <div class="servo-box">
        <svg viewBox="0 0 100 62" width="90" height="56">
          <path d="M 14 52 A 36 36 0 0 1 86 52" fill="none" stroke="#cbd5e1" stroke-width="6" stroke-linecap="round"/>
          <g id="servoArm" transform="rotate(0 50 52)">
            <line x1="50" y1="52" x2="18" y2="52" stroke="#2563eb" stroke-width="5" stroke-linecap="round"/>
            <circle cx="18" cy="52" r="4" fill="#d97706"/>
          </g>
          <circle cx="50" cy="52" r="7" fill="#475569"/>
          <circle cx="50" cy="52" r="3" fill="#ffffff"/>
        </svg>
        <div class="servo-lbl">Servo Angle</div>
        <div class="servo-deg"><span id="servoDeg">0</span>&deg;</div>
      </div>
    </div>
    <div id="delayBanner" class="delay-banner">NO ASSIST &mdash; Delayed stopping...</div>
  </div>

  <div class="card">
    <div class="sec-title">Operating Mode</div>
    <div class="toggles">
      <button id="btnEngine" class="tgl on-green" onclick="toggleEngine()">
        <small>VEHICLE ENGINE</small>
        <strong id="engState">ON</strong>
      </button>
      <button id="btnAssist" class="tgl" onclick="toggleAssist()">
        <small>EMERGENCY ASSIST</small>
        <strong id="astState">OFF</strong>
      </button>
    </div>
    <div class="quick">
      <button id="q1" class="qbtn active" onclick="setMode(1,0)">Case 1: Engine ON</button>
      <button id="q2" class="qbtn" onclick="setMode(0,0)">Case 2: No Assist</button>
      <button id="q3" class="qbtn" onclick="setMode(0,1)">Case 3: Assist ON</button>
    </div>
  </div>

  <div class="card">
    <div class="drive-opts">
      <span class="sec-title" style="margin:0">Vehicle Controls</span>
      <label style="display:flex;align-items:center;gap:5px;cursor:pointer">
        <input type="checkbox" id="holdMode"> Hold-to-move
      </label>
    </div>
    <div class="dpad">
      <div></div>
      <button class="dbtn" id="btnFwd" data-cmd="fwd"><span class="arr">&#9650;</span>FWD</button>
      <div></div>
      <button class="dbtn" id="btnLeft" data-cmd="left"><span class="arr">&#9664;</span>LEFT</button>
      <button class="dbtn stop-btn" id="btnStop" onclick="sendCmd('stop')">STOP<span style="font-size:.66rem;font-weight:600;opacity:.9">BRAKE</span></button>
      <button class="dbtn" id="btnRight" data-cmd="right"><span class="arr">&#9654;</span>RIGHT</button>
      <div></div>
      <button class="dbtn" id="btnBack" data-cmd="back"><span class="arr">&#9660;</span>REV</button>
      <div></div>
    </div>
    <div class="range-row">
      <span style="color:var(--muted);font-weight:600">Speed</span>
      <input type="range" id="spdRange" min="100" max="255" value="210" oninput="spdVal.textContent=Math.round(this.value*100/255)+'%'" onchange="saveSpeed()">
      <span id="spdVal" style="width:36px;text-align:right;font-weight:700">82%</span>
    </div>
  </div>

  <div class="card">
    <div class="sec-title">Latest Action</div>
    <div id="eventLog" class="log">Connecting to ESP32...</div>
  </div>

  <div class="card">
    <details>
      <summary>&#9881; Servo &amp; Braking Calibration (tap to expand)</summary>
      <div class="cfg-grid">
        <div class="field"><label>Servo Rest Angle (&deg;)</label><input type="number" id="cfgRest" min="0" max="180" value="0"></div>
        <div class="field"><label>Servo Brake Angle (&deg;)</label><input type="number" id="cfgBrake" min="0" max="180" value="90"></div>
        <div class="field"><label>Case 2 Stop Delay (ms)</label><input type="number" id="cfgDelay" min="500" max="4000" step="100" value="1800"></div>
        <div class="field"><label>Case 3 Blink Speed (ms)</label><input type="number" id="cfgBlink" min="150" max="1000" step="50" value="350"></div>
      </div>
      <div class="cfg-actions">
        <button class="sbtn" onclick="testServo('rest')">Test Rest</button>
        <button class="sbtn" onclick="testServo('brake')">Test Brake</button>
        <button class="sbtn pri" onclick="saveConfig()">Save</button>
      </div>
    </details>
  </div>

  <div class="note">Prototype demonstration only &mdash; requires engineering validation before road-vehicle use.</div>
</div>

<script>
let st={engine:true,assist:false};
let cfgLoaded=false;

function q(id){return document.getElementById(id);}
function api(url){return fetch(url,{cache:'no-store'}).then(r=>r.json()).then(render).catch(()=>{q('wifiTxt').textContent='Disconnected';q('wifiDot').className='dot';q('sigBanner').className='sig-banner off';q('sigDot').className='dot red-on';q('sigBigTxt').textContent='ESP32 SIGNAL: DISCONNECTED';});}

function sendCmd(c){api('/api/control?cmd='+c);}
function setMode(e,a){api('/api/mode?engine='+e+'&assist='+a);}
function toggleEngine(){setMode(st.engine?0:1, st.assist?1:0);}
function toggleAssist(){setMode(st.engine?1:0, st.assist?0:1);}
function saveSpeed(){api('/api/config?speed='+q('spdRange').value);}
function testServo(pos){api('/api/servo?test='+pos);}
function saveConfig(){
  api('/api/config?rest='+q('cfgRest').value+'&brake='+q('cfgBrake').value+'&delay='+q('cfgDelay').value+'&blink='+q('cfgBlink').value+'&speed='+q('spdRange').value);
}

['btnFwd','btnBack','btnLeft','btnRight'].forEach(id=>{
  const el=q(id), cmd=el.dataset.cmd;
  const start=e=>{if(q('holdMode').checked){e.preventDefault();sendCmd(cmd);}};
  const end=()=>{if(q('holdMode').checked)sendCmd('stop');};
  el.addEventListener('click',()=>{if(!q('holdMode').checked)sendCmd(cmd);});
  el.addEventListener('mousedown',start);
  el.addEventListener('touchstart',start,{passive:false});
  el.addEventListener('mouseup',end);
  el.addEventListener('mouseleave',end);
  el.addEventListener('touchend',end);
});

function render(d){
  st.engine=d.engine; st.assist=d.assist;
  q('ledRed').className='dot'+(d.ledR?' red-on':'');
  q('ledGreen').className='dot'+(d.ledG?' green-on':'');
  q('ledBlue').className='dot'+(d.ledB?' blue-on':'');
  q('wifiDot').className='dot'+(d.ledB?' blue-on':'');
  q('wifiTxt').textContent=d.wifiConnected?'Connected':(d.apMode?'Hotspot':'Searching');
  const sb=q('sigBanner'),sd=q('sigDot'),stx=q('sigBigTxt'),sip=q('sigIpTxt');
  if(d.wifiConnected){sb.className='sig-banner ok';sd.className='dot blue-on';stx.textContent='ESP32 SIGNAL: CONNECTED';}
  else if(d.apMode){sb.className='sig-banner wait';sd.className='dot'+(d.ledB?' blue-on':'');stx.textContent='ESP32 SIGNAL: HOTSPOT READY';}
  else{sb.className='sig-banner wait';sd.className='dot'+(d.ledB?' blue-on':'');stx.textContent='ESP32 SIGNAL: SEARCHING...';}
  sip.textContent='IP: '+(d.ip||'--');

  const b=q('caseBadge');
  b.className='case-badge c'+d.activeCase;
  b.textContent=d.activeCase===1?'CASE 1: ENGINE ON':(d.activeCase===2?'CASE 2: ENGINE OFF (NO ASSIST)':'CASE 3: ENGINE OFF (ASSIST ON)');

  q('q1').className='qbtn'+(d.activeCase===1?' active':'');
  q('q2').className='qbtn'+(d.activeCase===2?' active':'');
  q('q3').className='qbtn'+(d.activeCase===3?' active':'');

  const be=q('btnEngine'), ba=q('btnAssist');
  q('engState').textContent=d.engine?'ON':'OFF';
  be.className='tgl '+(d.engine?'on-green':'on-red');
  q('astState').textContent=d.assist?'ON':'OFF';
  ba.className='tgl '+(d.assist?'on-amber':'');

  q('buzTxt').textContent=d.buzzer;
  q('drvTxt').textContent=d.cmd.toUpperCase();
  q('servoDeg').textContent=d.servoAngle;
  q('servoArm').setAttribute('transform','rotate('+d.servoAngle+' 50 52)');

  const map={fwd:'btnFwd',back:'btnBack',left:'btnLeft',right:'btnRight'};
  Object.values(map).forEach(id=>q(id).classList.remove('active'));
  if(map[d.cmd]) q(map[d.cmd]).classList.add('active');

  const db=q('delayBanner');
  if(d.delayedStopping){db.classList.add('show');db.textContent='NO ASSIST — Stopping in '+(d.delayRemMs/1000).toFixed(1)+' s';}
  else{db.classList.remove('show');}

  q('eventLog').textContent=d.event;
  if(!cfgLoaded){
    cfgLoaded=true;
    q('cfgRest').value=d.restAngle;
    q('cfgBrake').value=d.brakeAngle;
    q('cfgDelay').value=d.stopDelayMs;
    q('cfgBlink').value=d.blinkMs;
    q('spdRange').value=d.speed;
    q('spdVal').textContent=Math.round(d.speed*100/255)+'%';
  }
}

setInterval(()=>api('/api/status'),180);
api('/api/status');
</script>
</body>
</html>
)rawliteral";

// ============================================================================
// 8. REST API HANDLERS
// ============================================================================

String jsonEscape(const String& s) {
  String out;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '\"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else out += c;
  }
  return out;
}

void addCorsHeaders() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void sendStatusJson() {
  unsigned long remMs = 0;
  if (delayedStopping) {
    unsigned long elapsed = millis() - delayedStopStart;
    remMs = (elapsed < unassistedStopDelayMs) ? (unassistedStopDelayMs - elapsed) : 0;
  }

  bool wifiConn = (WiFi.status() == WL_CONNECTED) ||
                  (apFallbackActive && WiFi.softAPgetStationNum() > 0);
  String activeIp = (WiFi.status() == WL_CONNECTED)
                      ? WiFi.localIP().toString()
                      : (apFallbackActive ? WiFi.softAPIP().toString() : "0.0.0.0");

  String json = "{";
  json += "\"engine\":" + String(engineOn ? "true" : "false") + ",";
  json += "\"assist\":" + String(brakeAssistOn ? "true" : "false") + ",";
  json += "\"activeCase\":" + String(getActiveCase()) + ",";
  json += "\"cmd\":\"" + String(driveCmdToString(currentCmd)) + "\",";
  json += "\"delayedStopping\":" + String(delayedStopping ? "true" : "false") + ",";
  json += "\"delayRemMs\":" + String(remMs) + ",";
  json += "\"servoAngle\":" + String(currentServoAngle) + ",";
  json += "\"restAngle\":" + String(servoRestAngle) + ",";
  json += "\"brakeAngle\":" + String(servoBrakeAngle) + ",";
  json += "\"stopDelayMs\":" + String(unassistedStopDelayMs) + ",";
  json += "\"blinkMs\":" + String(case3BlinkIntervalMs) + ",";
  json += "\"speed\":" + String(motorSpeed) + ",";
  json += "\"ledR\":" + String(ledRedState ? "true" : "false") + ",";
  json += "\"ledG\":" + String(ledGreenState ? "true" : "false") + ",";
  json += "\"ledB\":" + String(ledBlueState ? "true" : "false") + ",";
  json += "\"wifiConnected\":" + String(wifiConn ? "true" : "false") + ",";
  json += "\"apMode\":" + String(apFallbackActive ? "true" : "false") + ",";
  json += "\"ip\":\"" + jsonEscape(activeIp) + "\",";
  json += "\"rssi\":" + String(WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0) + ",";
  json += "\"buzzer\":\"" + jsonEscape(buzzerModeLabel) + "\",";
  json += "\"event\":\"" + jsonEscape(lastEventText) + "\"";
  json += "}";

  addCorsHeaders();
  server.send(200, "application/json", json);
}

void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleStatus() {
  sendStatusJson();
}

void handleControl() {
  if (server.hasArg("cmd")) {
    String c = server.arg("cmd");
    if      (c == "fwd")   executeMoveCommand(CMD_FWD);
    else if (c == "back")  executeMoveCommand(CMD_BACK);
    else if (c == "left")  executeMoveCommand(CMD_LEFT);
    else if (c == "right") executeMoveCommand(CMD_RIGHT);
    else if (c == "stop")  executeStopCommand();
  }
  sendStatusJson();
}

void handleMode() {
  bool newEng = engineOn;
  bool newAst = brakeAssistOn;
  if (server.hasArg("engine")) newEng = (server.arg("engine").toInt() != 0);
  if (server.hasArg("assist")) newAst = (server.arg("assist").toInt() != 0);
  setSystemMode(newEng, newAst);
  sendStatusJson();
}

void handleConfig() {
  if (server.hasArg("rest"))  servoRestAngle        = constrain(server.arg("rest").toInt(), 0, 180);
  if (server.hasArg("brake")) servoBrakeAngle       = constrain(server.arg("brake").toInt(), 0, 180);
  if (server.hasArg("delay")) unassistedStopDelayMs = constrain((long)server.arg("delay").toInt(), 500L, 4000L);
  if (server.hasArg("blink")) case3BlinkIntervalMs  = constrain((long)server.arg("blink").toInt(), 150L, 1500L);
  if (server.hasArg("speed")) {
    motorSpeed = constrain(server.arg("speed").toInt(), 80, 255);
    if (currentCmd != CMD_STOP) driveMotorsDirection(currentCmd, motorSpeed);
  }
  logEvent("Config saved (Servo " + String(servoRestAngle) + "->" + String(servoBrakeAngle) + " deg, Delay " + String(unassistedStopDelayMs) + " ms)");
  sendStatusJson();
}

void handleServoTest() {
  if (server.hasArg("test")) {
    String t = server.arg("test");
    if (t == "brake") {
      setServoAngle(servoBrakeAngle);
      brakeServoEngaged = true;
      logEvent("Servo test: moved to BRAKE angle (" + String(servoBrakeAngle) + " deg)");
    } else {
      setServoAngle(servoRestAngle);
      brakeServoEngaged = false;
      logEvent("Servo test: moved to REST angle (" + String(servoRestAngle) + " deg)");
    }
  }
  sendStatusJson();
}

// ============================================================================
// 9. SETUP & MAIN LOOP
// ============================================================================

void setup() {
  Serial.begin(115200);
  Serial.println("\n=== Mechanical Emergency Brake Assist System ===");

  // Configure LED pins
  pinMode(LED_RED_PIN,   OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_BLUE_PIN,  OUTPUT);
  writeLedPin(LED_RED_PIN,   false);
  writeLedPin(LED_GREEN_PIN, false);
  writeLedPin(LED_BLUE_PIN,  false);

  // Configure Motor Driver pins
  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(MOTOR_IN2_PIN, OUTPUT);
  pinMode(MOTOR_IN3_PIN, OUTPUT);
  pinMode(MOTOR_IN4_PIN, OUTPUT);
  if (USE_ENABLE_PWM_PINS) {
    pwmAttach(MOTOR_ENA_PIN, CH_MOTOR_A, 1000, 8);
    pwmAttach(MOTOR_ENB_PIN, CH_MOTOR_B, 1000, 8);
  }
  motorsCoastOff();

  // Configure Servo PWM (50 Hz, 14-bit)
  pwmAttach(SERVO_PIN, CH_SERVO, 50, 14);
  setServoAngle(servoRestAngle);

  // Configure Buzzer
  if (BUZZER_IS_PASSIVE) {
    pwmAttach(BUZZER_PIN, CH_BUZZER, 2000, 8);
    buzzerTone(0);
  } else {
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
  }

  // Connect Wi-Fi (Blue LED blinks until connected)
  setupWiFi();

  // Start Web Server routes
  server.on("/",            handleRoot);
  server.on("/api/status",  handleStatus);
  server.on("/api/control", handleControl);
  server.on("/api/mode",    handleMode);
  server.on("/api/config",  handleConfig);
  server.on("/api/servo",   handleServoTest);
  server.onNotFound([]() {
    if (server.method() == HTTP_OPTIONS) {
      addCorsHeaders();
      server.send(204);
      return;
    }
    server.send(404, "text/plain", "Not Found");
  });
  server.begin();
  Serial.println("[HTTP] Web Server started on port 80.");
}

void loop() {
  server.handleClient();
  updateWiFi();
  updateMotors();
  updateLEDs();
  updateBuzzer();
}
