#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// ===================== WiFi Access Point Settings =====================
const char* ssid = "Motor775_Control";
const char* password = "12345678";
WebServer server(80);

// ===================== Pin Definitions =====================
#define RPWM_PIN      25   // BTS7960 RPWM
#define EN_PIN        27   // BTS7960 R_EN & L_EN
#define ACS_PIN       34   // ACS712 OUT (via 10k/20k divider)
#define HALL_PIN      33   // A3144 Hall Effect Sensor
#define ONE_WIRE_BUS  4    // DS18B20 Data
#define SDA_PIN       21
#define SCL_PIN       22

// ===================== OLED Settings =====================
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
bool oledOk = false;

// ===================== Temperature Sensor =====================
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
DeviceAddress tempAddr;
bool tempSensorFound = false;
unsigned long lastValidTempTime = 0;
unsigned long tempRequestTime = 0;
bool conversionRequested = false;
const unsigned long CONVERSION_WAIT = 250; // ms for 10-bit resolution
const unsigned long TEMP_TIMEOUT = 8000;   // ms without valid reading -> fault

// ===================== Hall Effect Interrupt =====================
volatile unsigned long pulseCount = 0;
portMUX_TYPE hallMux = portMUX_INITIALIZER_UNLOCKED;

// ===================== Motor & Sensor Parameters =====================
const float ACS_SENSITIVITY = 0.100; // V/A for ACS712-20A
const float DIVIDER_RATIO   = 20.0 / (10.0 + 20.0); // 10k top, 20k bottom
float acsZeroVoltage = 2.5;

const float NOMINAL_VOLTAGE = 14.5;
const float MAX_TEMP_LIMIT  = 60.0; // (°C)
const float MAX_CURR_LIMIT  = 17.0; // (A)
const float PULSES_PER_REV  = 1.0;  // Adjust if using multiple magnets

// ===================== PWM Settings (ESP32 Core 3.x) =====================
const int PWM_FREQ = 5000;
const int PWM_RES  = 8; // 0 - 255

// ===================== Global Variables =====================
unsigned long lastRpmTime = 0;
unsigned long lastCurrTime = 0;
unsigned long lastOledTime = 0;

float currentRPM = 0.0;
float temperatureC = 25.0;
float currentAmps = 0.0;
float powerWatts = 0.0;
bool tempDisconnected = false;

int pwmValue = 0;
bool isFault = false;
String faultReason = "";

// ===================== Hall Effect Interrupt =====================
void IRAM_ATTR countPulse() {
  portENTER_CRITICAL_ISR(&hallMux);
  pulseCount++;
  portEXIT_CRITICAL_ISR(&hallMux);
}

// ===================== Read ACS712 Current =====================
float readCurrent() {
  const int samples = 100;
  float sumVoltage = 0.0;

  for (int i = 0; i < samples; i++) {
    uint32_t mv = analogReadMilliVolts(ACS_PIN);
    float pinVoltage = mv / 1000.0;
    float sensorVoltage = pinVoltage / DIVIDER_RATIO;
    sumVoltage += sensorVoltage;
    if ((i & 0x0F) == 0) yield();
  }

  float avgSensorVoltage = sumVoltage / samples;
  float amps = (avgSensorVoltage - acsZeroVoltage) / ACS_SENSITIVITY;

  if (fabs(amps) < 0.15f) amps = 0.0f;
  return fabs(amps);
}

// ===================== Calibrate ACS712 Zero Point =====================
void calibrateACS() {
  const int samples = 200;
  float sumVoltage = 0.0;
  for (int i = 0; i < samples; i++) {
    uint32_t mv = analogReadMilliVolts(ACS_PIN);
    float pinVoltage = mv / 1000.0;
    sumVoltage += (pinVoltage / DIVIDER_RATIO);
    delay(2);
  }
  acsZeroVoltage = sumVoltage / samples;
  Serial.print("Calibrated ACS Zero Voltage: ");
  Serial.print(acsZeroVoltage, 3);
  Serial.println(" V");
}

// ===================== Apply Motor Speed =====================
void applyMotorSpeed(int val) {
  pwmValue = constrain(val, 0, 255);
  if (pwmValue == 0 || isFault) {
    pwmValue = 0;
    digitalWrite(EN_PIN, LOW);
    ledcWrite(RPWM_PIN, 0);
  } else {
    digitalWrite(EN_PIN, HIGH);
    ledcWrite(RPWM_PIN, pwmValue);
  }
}

// ===================== Init DS18B20 Helper =====================
void initTempSensor() {
  sensors.begin();
  sensors.setWaitForConversion(false);

  int count = sensors.getDeviceCount();
  Serial.print("DS18B20 devices found: ");
  Serial.println(count);

  tempSensorFound = sensors.getAddress(tempAddr, 0);
  if (tempSensorFound) {
    sensors.setResolution(tempAddr, 10);
    sensors.requestTemperaturesByAddress(tempAddr);
    tempRequestTime = millis();
    conversionRequested = true;
    lastValidTempTime = millis();
  } else {
    Serial.println("DS18B20 NOT FOUND - check wiring and 4.7k pull-up");
  }
}

// ===================== JSON Safe Escape =====================
String escapeJson(const String& s) {
  String out = "";
  out.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (c == '\n') {
      out += ' ';
    } else if (c != '\r') {
      out += c;
    }
  }
  return out;
}

// ===================== Offline HTML Web Page =====================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>775 DC Motor Control &amp; Monitoring</title>
  <style>
    :root {
      --bg: #070d1a;
      --card: #131f35;
      --border: #243554;
      --accent: #38bdf8;
      --ok: #22c55e;
      --warn: #f59e0b;
      --danger: #ef4444;
      --text: #f1f5f9;
      --muted: #94a3b8;
    }
    * {
      box-sizing: border-box;
      font-family: system-ui, -apple-system, "Segoe UI", Roboto, sans-serif;
    }
    body {
      margin: 0;
      padding: 16px;
      background: radial-gradient(circle at top, #132342 0%, var(--bg) 62%);
      color: var(--text);
      min-height: 100vh;
      overflow-x: hidden;
    }
    .wrap { max-width: 1152px; margin: 0 auto; display: flex; flex-direction: column; gap: 18px; }
    .card {
      background: linear-gradient(180deg, rgba(21, 34, 58, 0.94) 0%, rgba(13, 21, 38, 0.98) 100%);
      border: 1px solid var(--border);
      border-radius: 16px;
      padding: 16px 20px;
      box-shadow: 0 12px 30px rgba(0, 0, 0, 0.35);
    }
    .topbar { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 12px; }
    .badge {
      display: inline-flex; align-items: center; gap: 8px;
      padding: 6px 14px; border-radius: 999px; font-weight: 700; font-size: 13px;
      border: 1px solid transparent;
    }
    .badge-ok { background: rgba(34,197,94,0.15); color: #4ade80; border-color: rgba(34,197,94,0.45); }
    .badge-err { background: rgba(239,68,68,0.2); color: #fca5a5; border-color: rgba(239,68,68,0.7); }
    .dot { width: 10px; height: 10px; border-radius: 50%; background: currentColor; }
    .fault-pulse { animation: faultPulse 1.4s infinite; }
    @keyframes faultPulse {
      0%, 100% { box-shadow: 0 0 0 0 rgba(239, 68, 68, 0.45); }
      50% { box-shadow: 0 0 0 10px rgba(239, 68, 68, 0); }
    }
    .muted { color: var(--muted); font-size: 13px; }
    header.card { text-align: center; }
    h1 { margin: 0 0 6px; font-size: 26px; color: var(--accent); }
    h2 { margin: 0; font-size: 16px; }
    .toast {
      margin-top: 10px; padding: 8px 14px; border-radius: 10px;
      background: rgba(245,158,11,0.12); border: 1px solid rgba(245,158,11,0.35);
      color: #fcd34d; font-size: 13px; display: none;
    }
    .grid-5 { display: grid; grid-template-columns: repeat(auto-fit, minmax(170px, 1fr)); gap: 12px; }
    .metric { text-align: center; }
    .metric-label { font-size: 11px; text-transform: uppercase; letter-spacing: 0.06em; color: var(--muted); font-weight: 600; }
    .metric-val { margin-top: 6px; font-size: 28px; font-weight: 800; }
    .metric-unit { font-size: 13px; color: var(--accent); margin-left: 4px; }
    .grid-main { display: grid; grid-template-columns: repeat(auto-fit, minmax(320px, 1fr)); gap: 16px; }
    .stack { display: flex; flex-direction: column; gap: 16px; }
    .row-between { display: flex; align-items: center; justify-content: space-between; gap: 10px; }
    .tag { font-size: 12px; padding: 4px 10px; border-radius: 999px; background: #0f172a; border: 1px solid var(--border); color: #7dd3fc; }
    .canvas-box { width: 100%; height: 220px; border-radius: 12px; background: #050a14; border: 1px solid #1e293b; overflow: hidden; margin-top: 10px; }
    canvas.fluid-canvas { display: block; width: 100%; height: 100%; }
    .two-col { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 10px; }
    .mini-box { background: #0b1324; border: 1px solid #1e293b; border-radius: 10px; padding: 8px 12px; font-size: 12px; color: var(--muted); }
    .mini-box strong { color: var(--text); }
    input[type="range"].pwm-slider {
      -webkit-appearance: none; appearance: none; width: 100%; height: 12px;
      border-radius: 999px; background: #1e2f4d; outline: none; margin: 14px 0;
    }
    input[type="range"].pwm-slider::-webkit-slider-thumb {
      -webkit-appearance: none; appearance: none; width: 26px; height: 26px;
      border-radius: 50%; background: var(--accent); border: 3px solid #fff; cursor: pointer;
    }
    input[type="range"].pwm-slider:disabled { opacity: 0.4; cursor: not-allowed; }
    button {
      padding: 12px 14px; border-radius: 12px; font-weight: 700; font-size: 14px;
      border: 0; cursor: pointer; transition: opacity 0.15s;
    }
    button:disabled { opacity: 0.35; cursor: not-allowed; }
    .btn-stop { background: #dc2626; color: #fff; }
    .btn-reset { background: #f59e0b; color: #0f172a; }
    .oled-bezel { background: #05070a; border: 2px solid #2b3b55; border-radius: 12px; padding: 10px; margin-top: 10px; }
    .oled-aspect { width: 100%; aspect-ratio: 2 / 1; }
    .oled-canvas { image-rendering: pixelated; background: #030912; border-radius: 6px; }
    .log-box {
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
      font-size: 12px; color: #cbd5e1; background: #050a14; border: 1px solid #1e293b;
      border-radius: 12px; padding: 12px; height: 210px; overflow-y: auto; margin-top: 10px;
    }
    .legend { display: flex; gap: 14px; font-size: 12px; flex-wrap: wrap; }
    .legend span { display: inline-flex; align-items: center; gap: 6px; }
    .dot-sm { width: 9px; height: 9px; border-radius: 50%; }
  </style>
</head>
<body>
  <div class="wrap">
    <div class="card topbar">
      <div class="topbar">
        <span id="wifiBadge" class="badge badge-ok"><span class="dot"></span><span>Wi-Fi: Connected</span></span>
        <span class="muted">AP: <strong>Motor775_Control</strong> (192.168.4.1)</span>
      </div>
      <div class="muted">Limits: &le; 60&deg;C &middot; &le; 17.0A &middot; 14.5V Nom</div>
    </div>

    <header class="card">
      <h1>775 DC Motor Control &amp; Monitoring</h1>
      <div class="muted">BTS7960 PWM &middot; ACS712-20A &middot; A3144 Hall &middot; DS18B20 &middot; SSD1306 (Offline AP)</div>
      <div style="margin-top:12px;">
        <div id="statusBadge" class="badge badge-ok"><span class="dot"></span><span>System Normal</span></div>
      </div>
      <div id="toastMsg" class="toast"></div>
    </header>

    <section class="grid-5">
      <div class="card metric"><div class="metric-label">Speed (A3144)</div><div class="metric-val"><span id="rpmVal">0</span><span class="metric-unit">RPM</span></div></div>
      <div class="card metric"><div class="metric-label">Temp (DS18B20)</div><div class="metric-val"><span id="tempVal">0.0</span><span class="metric-unit">&deg;C</span></div></div>
      <div class="card metric"><div class="metric-label">Current (ACS712)</div><div class="metric-val"><span id="currVal">0.00</span><span class="metric-unit">A</span></div></div>
      <div class="card metric"><div class="metric-label">Bus Voltage</div><div class="metric-val"><span id="voltVal">14.5</span><span class="metric-unit">V</span></div></div>
      <div class="card metric"><div class="metric-label">Est. Power</div><div class="metric-val"><span id="powerVal">0.0</span><span class="metric-unit">W</span></div></div>
    </section>

    <section class="grid-main">
      <div class="card">
        <div class="row-between">
          <h2>775 DC Motor Rotor</h2>
          <span id="rotorStateTag" class="tag">IDLE</span>
        </div>
        <div class="canvas-box"><canvas id="rotorCanvas" class="fluid-canvas"></canvas></div>
        <div class="two-col">
          <div class="mini-box">Hall Pulses/s: <strong id="pulseRate">0</strong></div>
          <div class="mini-box">Duty Cycle: <strong id="dutyReadout">0%</strong></div>
        </div>
      </div>

      <div class="stack">
        <div class="card">
          <div class="row-between">
            <div>
              <h2>Speed Control (PWM)</h2>
              <div class="muted">Single-direction BTS7960 control (0&ndash;255)</div>
            </div>
            <div style="text-align:right;">
              <div style="font-size:22px;font-weight:800;color:#38bdf8;"><span id="pwmPct">0</span>%</div>
              <div class="muted">PWM: <span id="pwmRaw">0</span></div>
            </div>
          </div>
          <input id="speedSlider" type="range" min="0" max="255" value="0" class="pwm-slider" />
          <div class="two-col">
            <button id="stopBtn" type="button" class="btn-stop">EMERGENCY STOP (0)</button>
            <button id="resetBtn" type="button" class="btn-reset" disabled>RESET FAULT</button>
          </div>
        </div>

        <div class="card">
          <div class="row-between">
            <h2>SSD1306 OLED Preview</h2>
            <span class="muted">I2C 0x3C</span>
          </div>
          <div class="oled-bezel">
            <div class="oled-aspect"><canvas id="oledCanvas" class="fluid-canvas oled-canvas"></canvas></div>
          </div>
        </div>
      </div>
    </section>

    <section class="grid-main">
      <div class="card">
        <div class="row-between">
          <h2>Live Telemetry Trend</h2>
          <div class="legend">
            <span style="color:#38bdf8;"><i class="dot-sm" style="background:#38bdf8;"></i>RPM %</span>
            <span style="color:#f59e0b;"><i class="dot-sm" style="background:#f59e0b;"></i>Temp &deg;C</span>
            <span style="color:#22c55e;"><i class="dot-sm" style="background:#22c55e;"></i>Current A</span>
          </div>
        </div>
        <div class="canvas-box"><canvas id="chartCanvas" class="fluid-canvas"></canvas></div>
      </div>

      <div class="card">
        <h2>Event Log</h2>
        <div id="eventLog" class="log-box"></div>
      </div>
    </section>
  </div>

  <script>
    (function () {
      const MAX_RPM = 12000;
      let isDragging = false, isFetching = false, failCount = 0;
      let lastFaultState = false, lastFaultReason = '';

      const state = {
        pwm: 0, rpm: 0, tempC: 0.0, currentA: 0.0, voltageV: 14.5, powerW: 0.0,
        tempDisconnected: false, wifiConnected: true, fault: false, faultReason: '',
        rotorAngle: 0,
        history: Array.from({ length: 60 }, () => ({ rpmPct: 0, temp: 0, curr: 0 }))
      };

      const el = {
        wifiBadge: document.getElementById('wifiBadge'),
        statusBadge: document.getElementById('statusBadge'),
        toastMsg: document.getElementById('toastMsg'),
        rpmVal: document.getElementById('rpmVal'),
        tempVal: document.getElementById('tempVal'),
        currVal: document.getElementById('currVal'),
        voltVal: document.getElementById('voltVal'),
        powerVal: document.getElementById('powerVal'),
        pwmPct: document.getElementById('pwmPct'),
        pwmRaw: document.getElementById('pwmRaw'),
        dutyReadout: document.getElementById('dutyReadout'),
        pulseRate: document.getElementById('pulseRate'),
        rotorStateTag: document.getElementById('rotorStateTag'),
        speedSlider: document.getElementById('speedSlider'),
        stopBtn: document.getElementById('stopBtn'),
        resetBtn: document.getElementById('resetBtn'),
        eventLog: document.getElementById('eventLog'),
        rotorCanvas: document.getElementById('rotorCanvas'),
        oledCanvas: document.getElementById('oledCanvas'),
        chartCanvas: document.getElementById('chartCanvas')
      };

      function logEvent(msg) {
        const now = new Date().toLocaleTimeString('en-US', { hour12: false });
        const line = document.createElement('div');
        line.textContent = `[${now}] ${msg}`;
        el.eventLog.prepend(line);
        while (el.eventLog.children.length > 35) el.eventLog.removeChild(el.eventLog.lastChild);
      }

      function showToast(msg) { el.toastMsg.textContent = msg; el.toastMsg.style.display = 'block'; }
      function clearToast() { el.toastMsg.textContent = ''; el.toastMsg.style.display = 'none'; }

      function setWifiState(connected) {
        if (connected) {
          if (!state.wifiConnected) logEvent('Wi-Fi link restored.');
          failCount = 0; state.wifiConnected = true;
        } else {
          failCount++;
          if (failCount >= 2 && state.wifiConnected) { state.wifiConnected = false; logEvent('Wi-Fi link lost.'); }
        }
      }

      function syncUI() {
        const dutyPct = Math.round((state.pwm / 255) * 100);
        if (!isDragging) {
          el.speedSlider.value = state.pwm;
          el.pwmPct.textContent = dutyPct;
          el.pwmRaw.textContent = state.pwm;
          el.dutyReadout.textContent = `${dutyPct}%`;
        }
        el.speedSlider.disabled = state.fault;
        el.resetBtn.disabled = !state.fault;

        el.rpmVal.textContent = Math.round(state.rpm);
        el.pulseRate.textContent = Math.round(state.rpm / 60);
        el.tempVal.textContent = state.tempDisconnected ? 'ERR' : state.tempC.toFixed(1);
        el.currVal.textContent = state.currentA.toFixed(2);
        el.voltVal.textContent = state.voltageV.toFixed(1);
        el.powerVal.textContent = state.powerW.toFixed(1);

        el.wifiBadge.className = state.wifiConnected ? 'badge badge-ok' : 'badge badge-err';
        el.wifiBadge.innerHTML = state.wifiConnected
          ? '<span class="dot"></span><span>Wi-Fi: Connected</span>'
          : '<span class="dot"></span><span>Wi-Fi: Disconnected</span>';

        if (state.fault) {
          el.statusBadge.className = 'badge badge-err fault-pulse';
          el.statusBadge.innerHTML = `<span class="dot"></span><span>WARNING: ${state.faultReason} (Stopped)</span>`;
          el.rotorStateTag.textContent = 'FAULT STOP';
        } else {
          el.statusBadge.className = 'badge badge-ok';
          el.statusBadge.innerHTML = '<span class="dot"></span><span>System Normal</span>';
          el.rotorStateTag.textContent = state.pwm > 0 ? 'RUNNING' : 'IDLE';
        }
      }

      function sendSpeed(val) {
        const clamped = Math.max(0, Math.min(255, Number(val) || 0));
        const pct = Math.round((clamped / 255) * 100);
        el.pwmPct.textContent = pct; el.pwmRaw.textContent = clamped; el.dutyReadout.textContent = `${pct}%`;
        fetch('/set?speed=' + clamped).then(() => setWifiState(true)).catch(() => setWifiState(false));
      }

      function emergencyStop() {
        el.speedSlider.value = 0; sendSpeed(0); logEvent('EMERGENCY STOP requested.');
      }

      function resetFault() {
        fetch('/reset')
          .then(res => res.text().then(msg => ({ ok: res.ok, msg })))
          .then(({ ok, msg }) => {
            setWifiState(true);
            if (ok && msg === 'OK') { clearToast(); el.speedSlider.value = 0; sendSpeed(0); logEvent('Fault cleared.'); }
            else { showToast(msg); logEvent(msg); }
            updateData();
          })
          .catch(() => setWifiState(false));
      }

      function updateData() {
        if (isFetching) return;
        isFetching = true;
        fetch('/data', { cache: 'no-store' })
          .then(res => res.json())
          .then(d => {
            setWifiState(true);
            state.rpm = Number(d.rpm) || 0;
            state.tempC = Number(d.temp) || 0;
            state.currentA = Number(d.curr) || 0;
            state.voltageV = Number(d.volt) || 14.5;
            state.powerW = Number(d.power) || 0;
            state.pwm = Number(d.pwm) || 0;
            state.fault = Boolean(d.fault);
            state.faultReason = String(d.reason || '');
            state.tempDisconnected = Boolean(d.tempDisconnected);
            if (state.fault && (!lastFaultState || lastFaultReason !== state.faultReason)) {
              logEvent(`FAULT: ${state.faultReason} — motor stopped.`);
            }
            lastFaultState = state.fault; lastFaultReason = state.faultReason;
            state.history.push({
              rpmPct: Math.min(100, (state.rpm / MAX_RPM) * 100),
              temp: state.tempDisconnected ? 0 : state.tempC,
              curr: state.currentA
            });
            if (state.history.length > 60) state.history.shift();
            syncUI();
          })
          .catch(() => { setWifiState(false); syncUI(); })
          .finally(() => { isFetching = false; });
      }

      function resizeCanvas(canvas) {
        const rect = canvas.getBoundingClientRect();
        const dpr = Math.min(window.devicePixelRatio || 1, 2);
        const w = Math.max(1, Math.floor(rect.width * dpr));
        const h = Math.max(1, Math.floor(rect.height * dpr));
        if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
        return { w, h };
      }

      function drawRotor(dt) {
        const { w, h } = resizeCanvas(el.rotorCanvas);
        const ctx = el.rotorCanvas.getContext('2d');
        ctx.clearRect(0, 0, w, h);
        const cx = w / 2, cy = h / 2, radius = Math.min(w, h) * 0.34;
        state.rotorAngle = (state.rotorAngle + (state.rpm / 60) * Math.PI * 0.35 * dt) % (Math.PI * 2);
        ctx.beginPath(); ctx.arc(cx, cy, radius + 12, 0, Math.PI * 2);
        ctx.strokeStyle = state.fault ? '#ef4444' : '#334155'; ctx.lineWidth = 4; ctx.stroke();
        ctx.save(); ctx.translate(cx, cy); ctx.rotate(state.rotorAngle);
        ctx.beginPath(); ctx.arc(0, 0, radius, 0, Math.PI * 2);
        ctx.fillStyle = '#1e293b'; ctx.fill(); ctx.strokeStyle = '#475569'; ctx.lineWidth = 2; ctx.stroke();
        for (let i = 0; i < 3; i++) {
          ctx.save(); ctx.rotate((i * Math.PI * 2) / 3);
          ctx.fillStyle = i === 0 ? '#38bdf8' : '#64748b';
          ctx.fillRect(-radius * 0.14, -radius * 0.88, radius * 0.28, radius * 0.72);
          ctx.restore();
        }
        ctx.restore();
      }

      function drawOLED() {
        const { w, h } = resizeCanvas(el.oledCanvas);
        const ctx = el.oledCanvas.getContext('2d');
        ctx.clearRect(0, 0, w, h);
        const padX = w * 0.05, padY = h * 0.11, fs = Math.max(11, Math.floor(h * 0.14));
        ctx.fillStyle = '#7dd3fc'; ctx.font = `bold ${fs}px monospace`; ctx.textBaseline = 'top';
        ctx.fillText(state.fault ? `FAULT: ${state.faultReason}` : '775 MOTOR MONITOR', padX, padY);
        ctx.fillStyle = '#bae6fd';
        ctx.fillText(`RPM : ${Math.round(state.rpm)}`, padX, padY + fs * 1.6);
        ctx.fillText(`TEMP: ${state.tempDisconnected ? 'ERR' : state.tempC.toFixed(1) + ' C'}`, padX, padY + fs * 3.0);
        ctx.fillText(`CURR: ${state.currentA.toFixed(2)}A  P:${state.powerW.toFixed(0)}W`, padX, padY + fs * 4.4);
      }

      function drawChart() {
        const { w, h } = resizeCanvas(el.chartCanvas);
        const ctx = el.chartCanvas.getContext('2d');
        ctx.clearRect(0, 0, w, h);
        function plot(getter, maxVal, color) {
          ctx.beginPath();
          state.history.forEach((pt, idx) => {
            const x = (idx / (state.history.length - 1)) * w;
            const y = h - Math.max(0, Math.min(1, getter(pt) / maxVal)) * (h - 16) - 8;
            if (idx === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
          });
          ctx.strokeStyle = color; ctx.lineWidth = 2.5; ctx.stroke();
        }
        plot(p => p.rpmPct, 100, '#38bdf8');
        plot(p => p.temp, 100, '#f59e0b');
        plot(p => p.curr, 25, '#22c55e');
      }

      let lastFrame = performance.now();
      function frameLoop(now) {
        const dt = Math.min(0.05, (now - lastFrame) / 1000);
        lastFrame = now;
        drawRotor(dt); drawOLED(); drawChart();
        requestAnimationFrame(frameLoop);
      }

      el.speedSlider.addEventListener('mousedown', () => isDragging = true);
      el.speedSlider.addEventListener('touchstart', () => isDragging = true);
      window.addEventListener('mouseup', () => isDragging = false);
      window.addEventListener('touchend', () => isDragging = false);
      el.speedSlider.addEventListener('input', (e) => {
        const pct = Math.round((Number(e.target.value) / 255) * 100);
        el.pwmPct.textContent = pct; el.pwmRaw.textContent = e.target.value; el.dutyReadout.textContent = `${pct}%`;
      });
      el.speedSlider.addEventListener('change', (e) => sendSpeed(e.target.value));
      el.stopBtn.addEventListener('click', emergencyStop);
      el.resetBtn.addEventListener('click', resetFault);

      logEvent('Offline UI initialized (Motor775_Control AP).');
      syncUI(); updateData();
      setInterval(updateData, 600);
      requestAnimationFrame(frameLoop);
    })();
  </script>
</body>
</html>
)rawliteral";

// ===================== Web Server Handlers =====================
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleData() {
  bool disconnected = (millis() - lastValidTempTime) > TEMP_TIMEOUT;
  String json = "{";
  json += "\"rpm\":" + String(currentRPM, 1) + ",";
  json += "\"temp\":" + String(temperatureC, 1) + ",";
  json += "\"curr\":" + String(currentAmps, 2) + ",";
  json += "\"volt\":" + String(NOMINAL_VOLTAGE, 1) + ",";
  json += "\"power\":" + String(powerWatts, 1) + ",";
  json += "\"pwm\":" + String(pwmValue) + ",";
  json += "\"fault\":" + String(isFault ? "true" : "false") + ",";
  json += "\"tempDisconnected\":" + String(disconnected ? "true" : "false") + ",";
  json += "\"reason\":\"" + escapeJson(faultReason) + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

void handleSet() {
  if (server.hasArg("speed")) {
    int newSpeed = server.arg("speed").toInt();
    applyMotorSpeed(isFault ? 0 : newSpeed);
  }
  server.send(200, "text/plain", "OK");
}

void handleReset() {
  unsigned long now = millis();
  if (now - lastValidTempTime > TEMP_TIMEOUT) {
    server.send(409, "text/plain", "Cannot reset: Temp sensor still disconnected.");
    return;
  }
  if (temperatureC > MAX_TEMP_LIMIT) {
    server.send(409, "text/plain", "Cannot reset: Temperature is still too high.");
    return;
  }
  if (currentAmps > MAX_CURR_LIMIT) {
    server.send(409, "text/plain", "Cannot reset: Current is still too high.");
    return;
  }
  isFault = false;
  faultReason = "";
  applyMotorSpeed(0);
  server.send(200, "text/plain", "OK");
}

// ===================== Hardware OLED Refresh =====================
void updateOLED() {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(isFault ? ("FAULT:" + faultReason) : "775 MOTOR MONITOR");
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
  display.setCursor(0, 16);
  display.print("RPM : "); display.println((int)currentRPM);
  display.print("TEMP: ");
  if (tempDisconnected) display.println("ERR");
  else { display.print(temperatureC, 1); display.println(" C"); }
  display.print("CURR: "); display.print(currentAmps, 2);
  display.print("A P:"); display.print((int)powerWatts); display.println("W");
  display.display();
}

// ===================== Setup =====================
void setup() {
  Serial.begin(115200);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  pinMode(HALL_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL_PIN), countPulse, FALLING);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  ledcAttach(RPWM_PIN, PWM_FREQ, PWM_RES);
  applyMotorSpeed(0);

  Wire.begin(SDA_PIN, SCL_PIN);
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  if (oledOk) {
    display.clearDisplay();
    display.display();
  }

  calibrateACS();
  initTempSensor();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, password);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/set", handleSet);
  server.on("/reset", handleReset);
  server.begin();
}

// ===================== Loop =====================
void loop() {
  server.handleClient();
  unsigned long now = millis();

  // RPM every 1s
  if (now - lastRpmTime >= 1000) {
    unsigned long pulses;
    portENTER_CRITICAL(&hallMux);
    pulses = pulseCount;
    pulseCount = 0;
    portEXIT_CRITICAL(&hallMux);
    currentRPM = (pulses / PULSES_PER_REV) * 60.0f;
    lastRpmTime = now;
  }

  // Non-blocking DS18B20 conversion
  if (tempSensorFound) {
    if (!conversionRequested && (now - tempRequestTime >= 1000)) {
      sensors.requestTemperaturesByAddress(tempAddr);
      tempRequestTime = now;
      conversionRequested = true;
    } else if (conversionRequested && (now - tempRequestTime >= CONVERSION_WAIT)) {
      float t = sensors.getTempC(tempAddr);
      if (t > -55.0f && t < 125.0f && t != DEVICE_DISCONNECTED_C) {
        temperatureC = t;
        lastValidTempTime = now;
        tempDisconnected = false;
      }
      conversionRequested = false;
    }
  }
  tempDisconnected = (now - lastValidTempTime) > TEMP_TIMEOUT;

  // Current & fault checks every 500ms
  if (now - lastCurrTime >= 500) {
    currentAmps = readCurrent();
    powerWatts = currentAmps * NOMINAL_VOLTAGE;

    if (tempDisconnected) {
      isFault = true;
      faultReason = "TEMP_LOSS";
      applyMotorSpeed(0);
    } else if (temperatureC > MAX_TEMP_LIMIT) {
      isFault = true;
      faultReason = "OVERHEAT";
      applyMotorSpeed(0);
    } else if (currentAmps > MAX_CURR_LIMIT) {
      isFault = true;
      faultReason = "OVERCURRENT";
      applyMotorSpeed(0);
    }
    lastCurrTime = now;
  }

  // OLED every 400ms
  if (now - lastOledTime >= 400) {
    updateOLED();
    lastOledTime = now;
  }
}