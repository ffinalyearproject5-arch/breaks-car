// Zero-dependency Cloud Relay + Static Server for Render
// Connects https://breaks-car.onrender.com/ <-> ESP32 over HTTPS (no Mixed Content!)

const http = require('http');
const fs = require('fs');
const path = require('path');

const PORT = parseInt(process.env.PORT, 10) || 10000;
const INDEX_PATH = path.join(__dirname, 'web_preview', 'index.html');
const ESP_ONLINE_TIMEOUT_MS = 5000;

let lastEspStatus = null;
let lastEspSeenMs = 0;
let cmdQueue = [];

function cors(res) {
  res.setHeader('Access-Control-Allow-Origin', '*');
  res.setHeader('Access-Control-Allow-Methods', 'GET, POST, OPTIONS');
  res.setHeader('Access-Control-Allow-Headers', 'Content-Type');
  res.setHeader('Cache-Control', 'no-store');
}

function sendJson(res, status, obj) {
  cors(res);
  res.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8' });
  res.end(JSON.stringify(obj));
}

function enqueueCmd(line) {
  if (!line) return;
  cmdQueue.push(line);
  if (cmdQueue.length > 12) cmdQueue.shift();
  console.log('[QUEUE]', line, '| total:', cmdQueue.length);
}

function currentStatusPayload() {
  const ageMs = lastEspSeenMs ? Date.now() - lastEspSeenMs : -1;
  const online = lastEspSeenMs > 0 && ageMs < ESP_ONLINE_TIMEOUT_MS;
  return {
    serverMode: 'cloud',
    online,
    wifiConnected: online,
    ageMs,
    queuedCmds: cmdQueue.length,
    ...(lastEspStatus || {
      engine: true,
      assist: false,
      activeCase: 1,
      cmd: 'stop',
      delayedStopping: false,
      delayRemMs: 0,
      servoAngle: 0,
      restAngle: 0,
      brakeAngle: 50,
      stopDelayMs: 1800,
      blinkMs: 350,
      speed: 210,
      ledR: false,
      ledG: true,
      ledB: false,
      ip: '',
      rssi: 0,
      buzzer: 'SILENT',
      buzzerMuted: false,
      event: online ? 'Connected to ESP32' : 'Waiting for ESP32 cloud sync...'
    })
  };
}

const server = http.createServer((req, res) => {
  const urlObj = new URL(req.url || '/', `http://${req.headers.host || 'localhost'}`);
  const pathname = urlObj.pathname;
  const params = urlObj.searchParams;

  if (req.method === 'OPTIONS') {
    cors(res);
    res.writeHead(204);
    res.end();
    return;
  }

  if (pathname === '/healthz') {
    res.writeHead(200, { 'Content-Type': 'text/plain' });
    res.end('ok');
    return;
  }

  // --- ESP32 Cloud Sync Endpoint (POST telemetry, GET queued commands) ---
  if (pathname === '/api/esp/sync' && req.method === 'POST') {
    let body = '';
    req.on('data', chunk => {
      if (body.length < 8192) body += chunk;
    });
    req.on('end', () => {
      try {
        const data = JSON.parse(body || '{}');
        lastEspStatus = data;
        lastEspSeenMs = Date.now();
      } catch (_) {
        // Still mark heartbeat if payload arrived cleanly
        lastEspSeenMs = Date.now();
      }
      const out = cmdQueue.length ? cmdQueue.join('\n') : 'OK';
      if (cmdQueue.length) console.log('[SYNC TX -> ESP32]', cmdQueue.join(' | '));
      cmdQueue = [];
      cors(res);
      res.writeHead(200, { 'Content-Type': 'text/plain; charset=utf-8' });
      res.end(out);
    });
    return;
  }

  // --- Website API Routes ---
  if (pathname === '/api/status') {
    sendJson(res, 200, currentStatusPayload());
    return;
  }

  if (pathname === '/api/control') {
    const c = (params.get('cmd') || '').toLowerCase();
    if (['fwd', 'back', 'left', 'right', 'stop'].includes(c)) {
      enqueueCmd(`CMD:${c}`);
    }
    sendJson(res, 200, currentStatusPayload());
    return;
  }

  if (pathname === '/api/mode') {
    const e = params.has('engine') ? (parseInt(params.get('engine'), 10) ? 1 : 0) : (lastEspStatus?.engine ? 1 : 0);
    const a = params.has('assist') ? (parseInt(params.get('assist'), 10) ? 1 : 0) : (lastEspStatus?.assist ? 1 : 0);
    enqueueCmd(`MODE:${e}:${a}`);
    sendJson(res, 200, currentStatusPayload());
    return;
  }

  if (pathname === '/api/config') {
    const rest = params.has('rest') ? parseInt(params.get('rest'), 10) : (lastEspStatus?.restAngle ?? 0);
    const brake = params.has('brake') ? parseInt(params.get('brake'), 10) : (lastEspStatus?.brakeAngle ?? 50);
    const delay = params.has('delay') ? parseInt(params.get('delay'), 10) : (lastEspStatus?.stopDelayMs ?? 1800);
    const blink = params.has('blink') ? parseInt(params.get('blink'), 10) : (lastEspStatus?.blinkMs ?? 350);
    const speed = params.has('speed') ? parseInt(params.get('speed'), 10) : (lastEspStatus?.speed ?? 210);
    enqueueCmd(`CFG:${rest}:${brake}:${delay}:${blink}:${speed}`);
    sendJson(res, 200, currentStatusPayload());
    return;
  }

  if (pathname === '/api/servo') {
    const t = (params.get('test') || '').toLowerCase();
    if (t === 'rest' || t === 'brake' || t === 'cycle') {
      enqueueCmd(`SERVO:${t}`);
    }
    sendJson(res, 200, currentStatusPayload());
    return;
  }

  if (pathname === '/api/buzzer') {
    const m = parseInt(params.get('mute') || '0', 10) ? 1 : 0;
    enqueueCmd(`BUZZER:${m}`);
    sendJson(res, 200, currentStatusPayload());
    return;
  }

  // --- Serve Static Dashboard ---
  if (pathname === '/' || pathname === '/index.html') {
    fs.readFile(INDEX_PATH, (err, content) => {
      if (err) {
        res.writeHead(500, { 'Content-Type': 'text/plain' });
        res.end('Dashboard file missing');
        return;
      }
      res.writeHead(200, { 'Content-Type': 'text/html; charset=utf-8', 'Cache-Control': 'no-cache' });
      res.end(content);
    });
    return;
  }

  res.writeHead(404, { 'Content-Type': 'text/plain' });
  res.end('Not Found');
});

server.listen(PORT, '0.0.0.0', () => {
  console.log(`Brake Assist Cloud Relay listening on port ${PORT}`);
});
