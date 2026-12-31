# Mechanical Emergency Brake Assist System (ESP32 Prototype)

This project demonstrates a servo-assisted mechanical emergency brake system for cars when the engine is OFF, controlled over Wi-Fi from a mobile/desktop web dashboard hosted directly on the ESP32.

> **Safety Note:** This is a prototype/educational demonstration. Real road-vehicle braking systems require formal engineering analysis, certification, and controlled safety testing before any road use.

---

## Project Files

- [brake_assist_esp32.ino](file:///c:/Users/asus/Downloads/break%20car/brake_assist_esp32/brake_assist_esp32.ino) — Complete ESP32 Arduino sketch with embedded web dashboard (zero extra libraries required; works on ESP32 Arduino Core 2.x and 3.x).
- [index.html](file:///c:/Users/asus/Downloads/break%20car/web_preview/index.html) — Standalone PC browser simulator so you can test the UI, alternating Red/Green LEDs, delayed stop, servo sweep, and simulated buzzer audio before uploading to the ESP32.

---

## Default Wiring Pinout (ESP32 DevKit)

| Component | Module Pin | ESP32 GPIO | Notes |
|---|---|---|---|
| **Left DC Motor** (L298N / H-Bridge) | ENA | `GPIO 25` | PWM speed (optional if jumper left ON) |
| Left DC Motor | IN1 | `GPIO 26` | Direction A |
| Left DC Motor | IN2 | `GPIO 27` | Direction B |
| **Right DC Motor** | IN3 | `GPIO 14` | Direction A |
| Right DC Motor | IN4 | `GPIO 32` | Direction B |
| Right DC Motor | ENB | `GPIO 33` | PWM speed (optional if jumper left ON) |
| **Servo Motor** (Brake Assist) | Signal (Orange/Yellow) | `GPIO 13` | Power from external 5 V supply! |
| **Red LED** | Anode (+, via 220 Ω resistor) | `GPIO 18` | Mode indicator |
| **Green LED** | Anode (+, via 220 Ω resistor) | `GPIO 19` | Mode indicator |
| **Blue LED** | Anode (+, via 220 Ω resistor) | `GPIO 21` | Wi-Fi status indicator |
| **Buzzer** | Signal (+) | `GPIO 23` | Passive buzzer recommended for engine sound |

> **Important Power Tip:** Do **not** power the servo or DC motors directly from the ESP32 `3.3V` or `VIN` pin if they draw heavy current—use a separate 5 V / battery supply for the motors and servo, and connect all **GND** wires together (common ground). Otherwise the ESP32 may reset when the servo snaps to the brake angle.

---

## Operating Modes & LED Behavior

| Mode | Engine | Brake Assist | Red & Green LEDs | Buzzer | On Pressing **STOP / BRAKE** | Servo |
|---|---|---|---|---|---|---|
| **Case 1** | ON | — | **Green solid ON** (Red OFF) | Engine sound (idle hum / higher pitch while driving) | Immediate stop | Rest angle (`0°` default) |
| **Case 2** | OFF | OFF | **Red solid ON** (Green OFF) | **Short beep** (`70 ms` every `480 ms`) while moving or coasting; silent when parked | **Delayed stop (~1.8 s)** ramp-down / coast | Rest angle |
| **Case 3** | OFF | ON | **Red & Green blink alternately** (one after the other) | **Long beep** (`200 ms` every `450 ms`) while moving + emergency double-beep on stop | **Immediate hard stop** | Rotates to brake angle (`50°` default; `0°` = no brake) |

- **Blue LED (Wi-Fi):**
  - **Blinks** while searching or disconnected from Wi-Fi.
  - **Solid ON** when connected to Wi-Fi (or when a device connects in fallback hotspot mode).
- If you activate **Emergency Brake Assist (Case 3)** while the car is mid-delayed-stop in Case 2, it immediately overrides the coast, applies a hard brake, and engages the servo.
- Pressing any movement button (**FWD / REV / LEFT / RIGHT**) automatically returns the servo back to the rest angle.

---

## Quick Setup (Arduino IDE)

1. Open [brake_assist_esp32.ino](file:///c:/Users/asus/Downloads/break%20car/brake_assist_esp32/brake_assist_esp32.ino) in **Arduino IDE**.
2. Edit the top `USER CONFIGURATION` section:
   - Set `WIFI_SSID` and `WIFI_PASSWORD` to your Wi-Fi or phone hotspot.
   - *(Optional Fixed Personal IP)* Set `USE_STATIC_IP = true` and update `STATIC_IP`, `GATEWAY`, and `SUBNET` to match your router if you want the ESP32 to always keep the same personal IP (e.g., `192.168.1.184`).
   - Set your exact `servoRestAngle` and `servoBrakeAngle` (you can also tune them live from the website!).
   - If you use a **common-anode RGB LED**, set `RGB_COMMON_ANODE = true`.
   - If you use an **active buzzer**, set `BUZZER_IS_PASSIVE = false`.
3. Select your ESP32 board (e.g., *ESP32 Dev Module*) and COM port, then click **Upload**.
4. Open **Serial Monitor** at `115200` baud to see the ESP32's IP address (or connect to fallback hotspot **`BrakeAssist-ESP32`**, password **`12345678`**, which uses **`http://192.168.4.1/`**).

### Two Ways to Control the Vehicle
1. **Direct Personal IP (no PC needed):** Open `http://<ESP32-IP>/` (or `http://192.168.4.1/` on the hotspot) directly on your phone or laptop browser.
2. **From the Full-Screen Website (`http://localhost:8080/`):** Enter your ESP32's IP in the top **ESP32 IP** bar and click **Connect IP**. CORS headers are enabled on all `/api/*` routes so the full-screen 2D dashboard directly controls the real ESP32 hardware and shows live **CONNECTED / SEARCHING / DISCONNECTED** status + RSSI signal!

---

## Live Calibration from the Website

Expand **Servo & Braking Calibration** at the bottom of the dashboard to adjust and test without re-uploading:
- **Servo Rest Angle** (`0°–180°`)
- **Servo Brake Angle** (`0°–180°`)
- **Case 2 Stop Delay** (`500–4000 ms`, default `1800 ms`)
- **Case 3 Red/Green Blink Speed** (`150–1500 ms`, default `350 ms`)
- **Test Rest / Test Brake** buttons to dial in your mechanical linkage safely.
