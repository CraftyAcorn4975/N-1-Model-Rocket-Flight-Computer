#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <TinyGPSPlus.h>
#include <MPU6500_WE.h>
#include <cmath>

// ============================================================================
// CONFIGURATION & NAMED CONSTANTS (RAW UNFILTERED CALIBRATION BUILD)
// ============================================================================
const char* AP_SSID        = "ESP32-7F3A";
const char* AP_PASS        = "RktCtrl#2026!"; // WPA2, >= 8 chars
const char* AUTH_TOKEN     = "MsnCtrl99";     // Required via X-Zero-Token header

// Hardware Pins
constexpr uint8_t I2C_SDA_PIN    = 21;
constexpr uint8_t I2C_SCL_PIN    = 22;
constexpr uint8_t GPS_RX_PIN     = 16;
constexpr uint8_t GPS_TX_PIN     = 17;
constexpr uint8_t SD_CS_PIN      = 5;
constexpr uint8_t BME280_ADDR    = 0x76;
constexpr uint8_t MPU6500_ADDR   = 0x68;

// Timing & Watchdog Constants
constexpr uint32_t WDT_TIMEOUT_SEC       = 15;      // Must exceed the ~10s a stalled Wi-Fi write can block
constexpr uint32_t SENSOR_INTERVAL_US    = 50000;   // 20 Hz loop
constexpr uint32_t SERIAL_INTERVAL_MS    = 250;     // 4 Hz Serial Monitor
constexpr uint32_t LOG_FLUSH_INTERVAL_MS = 1000;    // 1 Hz SD card flush
constexpr uint32_t ZERO_COOLDOWN_MS      = 5000;    // 5s rate limit on /zero
constexpr uint32_t GPS_MAX_AGE_MS        = 2000;
constexpr uint32_t LANDING_STILL_MS      = 3000;

// Raw Sensor Constants (No Smoothing / No Deadbands)
constexpr float GRAVITY_MS2              = 9.81f;
constexpr float ACCEL_NOISE_FLOOR_MS2    = 0.0f;    // Raw unclipped linear accel
constexpr float GYRO_YAW_DEADBAND_DPS    = 0.0f;    // Raw unclipped gyro yaw
constexpr float COMP_FILTER_GYRO_WEIGHT  = 0.96f;
constexpr float COMP_FILTER_ACCEL_WEIGHT = 0.04f;
constexpr float GPS_FUSION_ALPHA         = 0.50f;   // 50/50 raw blend so both GPS & IMU drift show
constexpr float LAUNCH_ACCEL_THRESH_MS2  = 7.5f;
constexpr float LAUNCH_ALT_BACKUP_M      = 4.0f;
constexpr float LAUNCH_VZ_BACKUP_MS      = 8.0f;    // Rejects pad pressure drift and carrying the rocket uphill
constexpr uint8_t LAUNCH_CONFIRM_SAMPLES = 4;
constexpr float APOGEE_MIN_ALT_M         = 5.0f;
constexpr float APOGEE_DESCENT_VZ_MS     = -1.5f;
constexpr float LANDED_G_TOLERANCE       = 0.15f;
constexpr float LANDED_ALT_TOLERANCE_M   = 1.0f;    // Altitude band; raw 20 Hz vz is too noisy to test
constexpr float METERS_PER_DEG_LAT       = 111320.0f;

// ============================================================================
// GLOBAL OBJECTS & STATE
// ============================================================================
WebServer server(80);
Preferences prefs;
MPU6500_WE myMPU6500 = MPU6500_WE(&Wire, MPU6500_ADDR);
Adafruit_BME280 bme;
TinyGPSPlus gps;

enum FlightState : uint8_t {
  STATE_STANDBY = 0,
  STATE_FLIGHT  = 1,
  STATE_APOGEE  = 2,
  STATE_LANDED  = 3
};
FlightState flightState = STATE_STANDBY;

// Soft-fail hardware health flags
bool bmeOk   = false;
bool imuOk   = false;
bool sdOk    = false;
bool sdError = false;

String currentLogFile = "/flight_01.csv";

// Timers
uint32_t lastSensorUs    = 0;
uint32_t lastSerialMs    = 0;
uint32_t lastLogFlushMs  = 0;
uint32_t lastZeroMs      = 0;
uint32_t launchMs        = 0;
uint32_t touchdownMs     = 0;
uint32_t stillStartMs    = 0;
float    stillRefAlt     = 0.0f;
uint8_t  launchSampleCnt = 0;

// Barometric & Environmental State
float groundPressureHpa  = 1013.25f;
float currentPressureHpa = 1013.25f;
float tempC              = 0.0f;
float humidityPct        = 0.0f;

// Position, Velocity & Inertial State
float posX = 0.0f, posY = 0.0f, posZ = 0.0f;
float prevPosZ = 0.0f;
float velX = 0.0f, velY = 0.0f, velZ = 0.0f;
float bodyAx = 0.0f, bodyAy = 0.0f, bodyAz = GRAVITY_MS2;
float rawLinAx = 0.0f, rawLinAy = 0.0f;
float netVerticalAccel = 0.0f;
float totalG = 1.0f;
float pitch = 0.0f, roll = 0.0f, yaw = 0.0f;

// Post-Flight Peak Records
float maxAltitude  = 0.0f;
float maxVelocityZ = 0.0f;
float maxGForce    = 1.0f;

// GPS & Non-Volatile Recovery Beacon
bool   hasOrigin    = false;
bool   gpsFix       = false;
double originLat    = 0.0, originLng    = 0.0;
double lastValidLat = 0.0, lastValidLng = 0.0;
int    currentSats  = 0;

// Crash-Safe Log Buffer
constexpr size_t LOG_BUF_SIZE = 512;
char   logBuf[LOG_BUF_SIZE];
size_t logLen = 0;

// ============================================================================
// UTILITY HELPERS
// ============================================================================

uint32_t microsDelta(uint32_t now, uint32_t prev) {
  return (uint32_t)(now - prev);
}

bool isAuthenticated() {
  return server.hasHeader("X-Zero-Token") && server.header("X-Zero-Token") == AUTH_TOKEN;
}

void setGPSAirborneMode() {
  const uint8_t ubxNav5[] = {
    0xB5, 0x62, 0x06, 0x24, 0x24, 0x00, 0xFF, 0xFF,
    0x08, // dynModel = 8 (Airborne <4g)
    0x03, // fixMode = 3 (Auto 2D/3D)
    0x00, 0x00, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00,
    0x05, 0x00, 0xFA, 0x00, 0xFA, 0x00, 0x64, 0x00,
    0x2C, 0x01, 0x00, 0x3C, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x54, 0x2C
  };
  Serial2.write(ubxNav5, sizeof(ubxNav5));
  delay(100);
}

String getNextLogFilename() {
  for (int i = 1; i <= 99; i++) {
    char fname[24];
    snprintf(fname, sizeof(fname), "/flight_%02d.csv", i);
    if (!SD.exists(fname)) {
      return String(fname);
    }
  }
  return "/flight_99.csv";
}

// ============================================================================
// SPACEX MONOCHROME MISSION CONTROL WEB UI
// ============================================================================
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML><html>
<head>
  <title>FLIGHT TELEMETRY // MISSION CONTROL</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    :root {
      --bg: #08080a;
      --panel: #111215;
      --panel-sub: #16181d;
      --border: #27272a;
      --border-hi: #3f3f46;
      --white: #fafafa;
      --silver: #a1a1aa;
      --muted: #71717a;
      --green: #22c55e;
      --amber: #f59e0b;
      --red: #ef4444;
    }
    * { box-sizing: border-box; user-select: none; }
    body {
      font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, Helvetica, Arial, sans-serif;
      background: var(--bg);
      color: var(--white);
      margin: 0;
      padding: 12px;
      letter-spacing: 0.4px;
      display: flex;
      flex-direction: column;
      min-height: 100vh;
    }
    .top-ribbon {
      display: grid;
      grid-template-columns: 1.4fr 1.1fr repeat(5, 0.85fr);
      gap: 10px;
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 4px;
      padding: 12px 16px;
      margin-bottom: 12px;
      align-items: center;
    }
    @media (max-width: 1050px) { .top-ribbon { grid-template-columns: repeat(2, 1fr); } }
    .phase-box { border-left: 3px solid var(--white); padding-left: 12px; }
    .micro-lbl { font-size: 0.62rem; color: var(--muted); text-transform: uppercase; letter-spacing: 1.4px; font-weight: 600; }
    .phase-val { font-size: 1.05rem; font-weight: 700; color: var(--white); letter-spacing: 1.5px; margin-top: 2px; }
    .met-val { font-family: 'Courier New', monospace; font-size: 1.35rem; font-weight: 700; color: var(--white); margin-top: 2px; }
    .stat-val { font-family: 'Courier New', monospace; font-size: 1.15rem; font-weight: 700; color: var(--white); margin-top: 2px; }
    .stat-unit { font-size: 0.72rem; color: var(--silver); margin-left: 3px; font-weight: 400; }

    .cockpit-grid {
      display: grid;
      grid-template-columns: 1.15fr 0.85fr 1.15fr;
      gap: 12px;
      flex: 1;
      margin-bottom: 12px;
    }
    @media (max-width: 1050px) { .cockpit-grid { grid-template-columns: 1fr; } }

    .screen {
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 4px;
      padding: 14px;
      display: flex;
      flex-direction: column;
      justify-content: space-between;
    }
    .screen-hdr {
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-size: 0.7rem;
      font-weight: 700;
      color: var(--silver);
      text-transform: uppercase;
      letter-spacing: 1.5px;
      border-bottom: 1px solid var(--border);
      padding-bottom: 8px;
      margin-bottom: 10px;
    }

    canvas {
      width: 100%;
      height: 320px;
      display: block;
      background: #0a0a0c;
      border: 1px solid #1f1f23;
      border-radius: 3px;
    }

    .angle-strip {
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: 6px;
      margin-top: 10px;
    }
    .ang-cell {
      background: var(--panel-sub);
      border: 1px solid var(--border);
      border-radius: 3px;
      padding: 6px 8px;
      text-align: center;
    }
    .ang-val { font-family: 'Courier New', monospace; font-size: 1.05rem; font-weight: 700; color: var(--white); margin-top: 2px; }

    .checklist { display: flex; flex-direction: column; gap: 7px; margin-bottom: 12px; }
    .chk-item {
      display: flex;
      justify-content: space-between;
      align-items: center;
      background: var(--panel-sub);
      border: 1px solid var(--border);
      padding: 8px 11px;
      border-radius: 3px;
      font-size: 0.78rem;
      color: var(--silver);
    }
    .chk-active { border-color: var(--white); color: var(--white); }
    .chk-done { border-left: 3px solid var(--green); color: var(--muted); }
    .pill {
      font-size: 0.62rem;
      font-weight: 700;
      padding: 2px 7px;
      border-radius: 2px;
      letter-spacing: 1px;
    }
    .pill-ok { background: rgba(34,197,94,0.12); color: var(--green); border: 1px solid var(--green); }
    .pill-wait { background: #18181b; color: var(--muted); border: 1px solid var(--border); }
    .pill-act { background: rgba(250,250,250,0.12); color: var(--white); border: 1px solid var(--white); }

    .telem-matrix {
      display: grid;
      grid-template-columns: repeat(3, 1fr);
      gap: 7px;
      background: #0a0a0c;
      border: 1px solid var(--border);
      border-radius: 4px;
      padding: 8px;
      text-align: center;
    }
    .d-cell { background: var(--panel-sub); padding: 9px 4px; border-radius: 3px; border: 1px solid #202024; }
    .d-num { font-family: 'Courier New', monospace; font-size: 1.15rem; font-weight: 700; color: var(--white); margin-top: 2px; }

    .switch-deck {
      display: grid;
      grid-template-columns: repeat(4, 1fr);
      gap: 10px;
      background: var(--panel);
      border: 1px solid var(--border);
      border-radius: 4px;
      padding: 10px;
    }
    @media (max-width: 800px) { .switch-deck { grid-template-columns: repeat(2, 1fr); } }
    .hw-btn {
      background: var(--panel-sub);
      border: 1px solid var(--border-hi);
      border-bottom: 2px solid var(--white);
      color: var(--white);
      padding: 10px 8px;
      border-radius: 3px;
      font-size: 0.74rem;
      font-weight: 700;
      letter-spacing: 1.2px;
      text-transform: uppercase;
      cursor: pointer;
      text-align: center;
      text-decoration: none;
      display: flex;
      flex-direction: column;
      align-items: center;
      justify-content: center;
      gap: 3px;
      transition: background 0.12s;
    }
    .hw-btn:hover:not(:disabled) { background: #22252c; }
    .hw-btn:disabled { opacity: 0.35; cursor: not-allowed; border-bottom-color: var(--muted); }
    .hw-warn { border-bottom-color: var(--amber); }
    .hw-ok { border-bottom-color: var(--green); }
    .hw-sub { font-size: 0.6rem; color: var(--muted); font-weight: 400; }
  </style>
</head>
<body>

  <div class="top-ribbon">
    <div class="phase-box">
      <div class="micro-lbl">FLIGHT STATE</div>
      <div class="phase-val" id="phase-txt">PAD STANDBY</div>
    </div>
    <div>
      <div class="micro-lbl">MISSION CLOCK</div>
      <div class="met-val" id="met">T - 00:00.0</div>
    </div>
    <div>
      <div class="micro-lbl">VERT VELOCITY</div>
      <div class="stat-val"><span id="vz">0.0</span><span class="stat-unit">m/s</span></div>
    </div>
    <div>
      <div class="micro-lbl">ALTITUDE (Z)</div>
      <div class="stat-val"><span id="alt">0.0</span><span class="stat-unit">m</span></div>
    </div>
    <div>
      <div class="micro-lbl">APOGEE (MAX)</div>
      <div class="stat-val"><span id="max-alt">0.0</span><span class="stat-unit">m</span></div>
    </div>
    <div>
      <div class="micro-lbl">TOTAL LOAD</div>
      <div class="stat-val"><span id="g-now">1.00</span><span class="stat-unit">G</span></div>
    </div>
    <div>
      <div class="micro-lbl">GNSS SATS</div>
      <div class="stat-val"><span id="sats">0</span><span class="stat-unit" id="fix-lbl">SRCH</span></div>
    </div>
  </div>

  <div class="cockpit-grid">

    <div class="screen">
      <div class="screen-hdr">
        <span>VEHICLE ATTITUDE // X-Y-Z BODY FRAME</span>
        <span id="tilt-badge" style="color:#fafafa;">TILT: 0.0&deg;</span>
      </div>
      <canvas id="hudCanvas" width="480" height="320"></canvas>
      <div class="angle-strip">
        <div class="ang-cell">
          <div class="micro-lbl">PITCH (X)</div>
          <div class="ang-val" id="pitch-val">0.0&deg;</div>
        </div>
        <div class="ang-cell">
          <div class="micro-lbl">ROLL (Y)</div>
          <div class="ang-val" id="roll-val">0.0&deg;</div>
        </div>
        <div class="ang-cell">
          <div class="micro-lbl">HEADING (Z)</div>
          <div class="ang-val" id="yaw-val">0.0&deg;</div>
        </div>
        <div class="ang-cell">
          <div class="micro-lbl">PEAK G</div>
          <div class="ang-val" id="max-g">1.00G</div>
        </div>
      </div>
    </div>

    <div class="screen">
      <div class="screen-hdr">
        <span>FLIGHT SEQUENCE &amp; AVIONICS</span>
        <span id="sys-msg" style="color:#22c55e;">NOMINAL</span>
      </div>

      <div class="checklist">
        <div class="chk-item" id="step-0">
          <span>1. Pad Alignment &amp; Baro Tare</span>
          <span class="pill pill-act" id="pill-0">READY</span>
        </div>
        <div class="chk-item" id="step-1">
          <span>2. Ignition &amp; Powered Ascent</span>
          <span class="pill pill-wait" id="pill-1">ARMED</span>
        </div>
        <div class="chk-item" id="step-2">
          <span>3. Apogee &amp; Recovery Descent</span>
          <span class="pill pill-wait" id="pill-2">PENDING</span>
        </div>
        <div class="chk-item" id="step-3">
          <span>4. Touchdown &amp; Beacon Hold</span>
          <span class="pill pill-wait" id="pill-3">PENDING</span>
        </div>
      </div>

      <div class="telem-matrix">
        <div class="d-cell">
          <div class="micro-lbl">BAY TEMP</div>
          <div class="d-num"><span id="temp">0.0</span><span class="stat-unit">&deg;C</span></div>
        </div>
        <div class="d-cell">
          <div class="micro-lbl">HUMIDITY</div>
          <div class="d-num"><span id="hum">0</span><span class="stat-unit">%</span></div>
        </div>
        <div class="d-cell">
          <div class="micro-lbl">MAX CLIMB</div>
          <div class="d-num"><span id="max-vz">0.0</span><span class="stat-unit">m/s</span></div>
        </div>
        <div class="d-cell">
          <div class="micro-lbl">ACCEL X</div>
          <div class="d-num"><span id="ax">0.0</span><span class="stat-unit">m/s&sup2;</span></div>
        </div>
        <div class="d-cell">
          <div class="micro-lbl">ACCEL Y</div>
          <div class="d-num"><span id="ay">0.0</span><span class="stat-unit">m/s&sup2;</span></div>
        </div>
        <div class="d-cell">
          <div class="micro-lbl">PRESSURE</div>
          <div class="d-num" style="font-size:1.05rem;"><span id="press">1013</span><span class="stat-unit">hPa</span></div>
        </div>
      </div>
    </div>

    <div class="screen">
      <div class="screen-hdr">
        <span>3D TRAJECTORY // X-Y-Z POSITION (METERS)</span>
        <span id="range-badge" style="color:#a1a1aa;">SLANT RANGE: 0.0m</span>
      </div>
      <canvas id="trajCanvas" width="480" height="320"></canvas>
      <div class="angle-strip">
        <div class="ang-cell">
          <div class="micro-lbl">EAST (X)</div>
          <div class="ang-val" id="px-val">0.0 m</div>
        </div>
        <div class="ang-cell">
          <div class="micro-lbl">NORTH (Y)</div>
          <div class="ang-val" id="py-val">0.0 m</div>
        </div>
        <div class="ang-cell">
          <div class="micro-lbl">ALTITUDE (Z)</div>
          <div class="ang-val" id="pz-val">0.0 m</div>
        </div>
        <div class="ang-cell">
          <div class="micro-lbl">DOWNRANGE</div>
          <div class="ang-val" id="dr-val">0.0 m</div>
        </div>
      </div>
    </div>

  </div>

  <div class="switch-deck">
    <button class="hw-btn hw-warn" id="zero-btn" onclick="zeroSensors()">
      <span>ZERO / TARE SENSORS</span>
      <span class="hw-sub" id="zero-sub">RESET BARO &amp; INERTIAL ORIGIN</span>
    </button>
    <button class="hw-btn" onclick="downloadCSV()">
      <span>DOWNLOAD FLIGHT CSV</span>
      <span class="hw-sub" id="sd-sub">EXTRACT MICROSD TELEMETRY</span>
    </button>
    <div class="hw-btn hw-ok" style="cursor:default;">
      <span>REC LAT: <span id="lat">0.000000</span></span>
      <span class="hw-sub">LAST CONFIRMED GNSS FIX</span>
    </div>
    <div class="hw-btn hw-ok" style="cursor:default;">
      <span>REC LNG: <span id="lng">0.000000</span></span>
      <span class="hw-sub">FLASH RECOVERY BEACON</span>
    </div>
  </div>

  <script>
    const API_TOKEN = "MsnCtrl99";
    let telem = { alt:0, vz:0, g:1.0, ax:0, ay:0, pitch:0, roll:0, yaw:0, px:0, py:0, lat:0, lng:0, sats:0, fix:false, state:0, met:0, maxAlt:0, maxVz:0, maxG:1.0, temp:0, hum:0, press:1013, sdErr:false, sdOk:true, bmeOk:true, imuOk:true, log:0 };
    let pathHistory = [{x:0, y:0, z:0}];

    function zeroSensors() {
      const msgEl = document.getElementById('sys-msg');
      msgEl.innerText = "ZEROING...";
      fetch('/zero', {
        method: 'POST',
        headers: { 'X-Zero-Token': API_TOKEN }
      }).then(async r => {
        const txt = await r.text();
        if (r.ok) {
          pathHistory = [{x:0, y:0, z:0}];
          msgEl.innerText = "ZEROED";
        } else {
          msgEl.innerText = txt;
        }
        setTimeout(() => { updateHealthBanner(); }, 2500);
      });
    }

    function downloadCSV() {
      const n = prompt('Flight log number (1-99). This session is recording to log ' + telem.log + '.', telem.log);
      if (n === null) return;
      fetch('/download?n=' + encodeURIComponent(n), {
        headers: { 'X-Zero-Token': API_TOKEN }
      }).then(async r => {
        if (!r.ok) {
          alert(await r.text());
          return;
        }
        const blob = await r.blob();
        const url = window.URL.createObjectURL(blob);
        const a = document.createElement('a');
        a.href = url;
        a.download = 'flight_' + n.padStart(2, '0') + '.csv';
        document.body.appendChild(a);
        a.click();
        a.remove();
        window.URL.revokeObjectURL(url);
      });
    }

    function updateHealthBanner() {
      const msgEl = document.getElementById('sys-msg');
      const missing = [['SD', telem.sdOk], ['BARO', telem.bmeOk], ['IMU', telem.imuOk]].filter(s => !s[1]).map(s => s[0]);
      if (missing.length) {
        msgEl.style.color = '#ef4444';
        msgEl.innerText = 'NOT FOUND: ' + missing.join(', ');
      } else if (telem.sdErr) {
        msgEl.style.color = '#ef4444';
        msgEl.innerText = 'SD WRITE FAULT';
      } else {
        msgEl.style.color = '#22c55e';
        msgEl.innerText = 'RAW CAL MODE';
      }
    }

    function rotate3D(p, pitchDeg, rollDeg, yawDeg) {
      const d2r = Math.PI / 180;
      const P = pitchDeg * d2r, R = rollDeg * d2r, Y = yawDeg * d2r;
      let x1 = p.x * Math.cos(R) - p.y * Math.sin(R);
      let y1 = p.x * Math.sin(R) + p.y * Math.cos(R);
      let z1 = p.z;
      let y2 = y1 * Math.cos(P) - z1 * Math.sin(P);
      let z2 = y1 * Math.sin(P) + z1 * Math.cos(P);
      let x2 = x1;
      let x3 = x2 * Math.cos(Y) + z2 * Math.sin(Y);
      let z3 = -x2 * Math.sin(Y) + z2 * Math.cos(Y);
      return { x: x3, y: y2, z: z3 };
    }

    function project(p, cx, cy, scale) {
      const fov = 460;
      const zOff = fov + p.z;
      const factor = fov / (zOff > 60 ? zOff : 60);
      return { x: cx + p.x * scale * factor, y: cy - p.y * scale * factor };
    }

    function drawAttitudeAxes() {
      const canvas = document.getElementById('hudCanvas');
      const ctx = canvas.getContext('2d');
      const w = canvas.width, h = canvas.height;
      ctx.clearRect(0, 0, w, h);

      const cx = w / 2, cy = h / 2 + 12;
      const viewP = 20, viewY = -32;

      function projRef(x, y, z) {
        return project(rotate3D({x: x, y: y, z: z}, viewP, 0, viewY), cx, cy, 1.0);
      }

      ctx.strokeStyle = '#1b1b20';
      ctx.lineWidth = 1;
      for (let g = -80; g <= 80; g += 40) {
        let a1 = projRef(g, 0, -80), a2 = projRef(g, 0, 80);
        ctx.beginPath(); ctx.moveTo(a1.x, a1.y); ctx.lineTo(a2.x, a2.y); ctx.stroke();
        let b1 = projRef(-80, 0, g), b2 = projRef(80, 0, g);
        ctx.beginPath(); ctx.moveTo(b1.x, b1.y); ctx.lineTo(b2.x, b2.y); ctx.stroke();
      }

      const origin = projRef(0, 0, 0);
      const axisLen = 115;
      const axX = projRef(axisLen, 0, 0);
      const axY = projRef(0, 0, axisLen);
      const axZ = projRef(0, axisLen + 15, 0);

      ctx.font = 'bold 11px monospace';
      ctx.strokeStyle = '#71717a';
      ctx.lineWidth = 1.5;

      ctx.beginPath(); ctx.moveTo(origin.x, origin.y); ctx.lineTo(axX.x, axX.y); ctx.stroke();
      ctx.fillStyle = '#a1a1aa';
      ctx.fillText('+X (PITCH)', axX.x + 6, axX.y + 4);

      ctx.beginPath(); ctx.moveTo(origin.x, origin.y); ctx.lineTo(axY.x, axY.y); ctx.stroke();
      ctx.fillText('+Y (ROLL)', axY.x - 24, axY.y + 14);

      ctx.strokeStyle = '#a1a1aa';
      ctx.beginPath(); ctx.moveTo(origin.x, origin.y); ctx.lineTo(axZ.x, axZ.y); ctx.stroke();
      ctx.fillStyle = '#fafafa';
      ctx.fillText('+Z (UP / HDG)', axZ.x - 36, axZ.y - 8);

      function projRocket(x, y, z) {
        let bodyPt = rotate3D({x: x, y: y, z: z}, telem.pitch, telem.roll, telem.yaw);
        let camPt = rotate3D(bodyPt, viewP, 0, viewY);
        return project(camPt, cx, cy, 1.05);
      }

      const rBody = 13, yBase = -55, yShoulder = 42, yTip = 82, segs = 12;

      function drawRing(yVal, rad, color) {
        ctx.strokeStyle = color;
        ctx.beginPath();
        for (let i = 0; i <= segs; i++) {
          let a = (i / segs) * Math.PI * 2;
          let pr = projRocket(Math.cos(a)*rad, yVal, Math.sin(a)*rad);
          if (i === 0) ctx.moveTo(pr.x, pr.y); else ctx.lineTo(pr.x, pr.y);
        }
        ctx.stroke();
      }

      ctx.lineWidth = 1.5;
      drawRing(yBase, rBody, '#e4e4e7');
      drawRing(0, rBody, '#52525b');
      drawRing(yShoulder, rBody, '#e4e4e7');

      let tip2D = projRocket(0, yTip, 0);
      for (let i = 0; i < segs; i += 2) {
        let a = (i / segs) * Math.PI * 2;
        let pBot = projRocket(Math.cos(a)*rBody, yBase, Math.sin(a)*rBody);
        let pTop = projRocket(Math.cos(a)*rBody, yShoulder, Math.sin(a)*rBody);
        ctx.strokeStyle = '#a1a1aa';
        ctx.beginPath(); ctx.moveTo(pBot.x, pBot.y); ctx.lineTo(pTop.x, pTop.y); ctx.lineTo(tip2D.x, tip2D.y); ctx.stroke();
      }

      ctx.strokeStyle = '#fafafa';
      ctx.lineWidth = 1.8;
      for (let f = 0; f < 4; f++) {
        let a = (f * Math.PI) / 2;
        let f1 = projRocket(Math.cos(a)*rBody, yBase+26, Math.sin(a)*rBody);
        let f2 = projRocket(Math.cos(a)*(rBody+20), yBase-4, Math.sin(a)*(rBody+20));
        let f3 = projRocket(Math.cos(a)*rBody, yBase, Math.sin(a)*rBody);
        ctx.beginPath(); ctx.moveTo(f1.x, f1.y); ctx.lineTo(f2.x, f2.y); ctx.lineTo(f3.x, f3.y); ctx.stroke();
      }

      if (telem.state === 1) {
        let flameLen = 28 + Math.random() * 20;
        let pNoz = projRocket(0, yBase, 0);
        let pFlame = projRocket(0, yBase - flameLen, 0);
        ctx.strokeStyle = '#f59e0b';
        ctx.lineWidth = 4;
        ctx.beginPath(); ctx.moveTo(pNoz.x, pNoz.y); ctx.lineTo(pFlame.x, pFlame.y); ctx.stroke();
      }
    }

    function drawTrajectoryAxes() {
      const canvas = document.getElementById('trajCanvas');
      const ctx = canvas.getContext('2d');
      const w = canvas.width, h = canvas.height;
      ctx.clearRect(0, 0, w, h);

      const cx = w * 0.48, cy = h * 0.72;
      const viewP = 22, viewY = -35;

      function projPlot(x, y, z) {
        return project(rotate3D({x: x, y: z, z: y}, viewP, 0, viewY), cx, cy, 1.0);
      }

      let rawMax = 10;
      pathHistory.forEach(pt => {
        rawMax = Math.max(rawMax, Math.abs(pt.x), Math.abs(pt.y), pt.z);
      });
      const steps = [10, 20, 50, 100, 200, 500, 1000, 2000];
      let axisMax = steps.find(s => s >= rawMax) || Math.ceil(rawMax / 500) * 500;

      const spanXY = 115;
      const spanZ  = 165;

      ctx.strokeStyle = '#1b1b20';
      ctx.lineWidth = 1;
      for (let i = -2; i <= 2; i++) {
        let d = (i / 2) * spanXY;
        let p1 = projPlot(d, -spanXY, 0), p2 = projPlot(d, spanXY, 0);
        ctx.beginPath(); ctx.moveTo(p1.x, p1.y); ctx.lineTo(p2.x, p2.y); ctx.stroke();
        let p3 = projPlot(-spanXY, d, 0), p4 = projPlot(spanXY, d, 0);
        ctx.beginPath(); ctx.moveTo(p3.x, p3.y); ctx.lineTo(p4.x, p4.y); ctx.stroke();
      }

      const orig = projPlot(0, 0, 0);
      const xPos = projPlot(spanXY, 0, 0);
      const yPos = projPlot(0, spanXY, 0);
      const zPos = projPlot(0, 0, spanZ);

      ctx.strokeStyle = '#71717a';
      ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(orig.x, orig.y); ctx.lineTo(xPos.x, xPos.y); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(orig.x, orig.y); ctx.lineTo(yPos.x, yPos.y); ctx.stroke();
      ctx.strokeStyle = '#a1a1aa';
      ctx.beginPath(); ctx.moveTo(orig.x, orig.y); ctx.lineTo(zPos.x, zPos.y); ctx.stroke();

      ctx.font = '10px monospace';
      ctx.fillStyle = '#a1a1aa';
      ctx.fillText(`+X: ${axisMax}m (E)`, xPos.x + 5, xPos.y + 4);
      ctx.fillText(`+Y: ${axisMax}m (N)`, yPos.x - 30, yPos.y + 14);

      let zHalf = projPlot(0, 0, spanZ * 0.5);
      ctx.fillStyle = '#71717a';
      ctx.fillText(`${axisMax / 2}m`, zHalf.x - 34, zHalf.y + 3);
      ctx.fillStyle = '#fafafa';
      ctx.font = 'bold 10px monospace';
      ctx.fillText(`+Z: ${axisMax}m (ALT)`, zPos.x - 42, zPos.y - 8);

      const scaleXY = spanXY / axisMax;
      const scaleZ  = spanZ / axisMax;

      if (pathHistory.length > 1) {
        ctx.strokeStyle = '#3f3f46';
        ctx.setLineDash([3, 3]);
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        pathHistory.forEach((pt, idx) => {
          let pr = projPlot(pt.x * scaleXY, pt.y * scaleXY, 0);
          if (idx === 0) ctx.moveTo(pr.x, pr.y); else ctx.lineTo(pr.x, pr.y);
        });
        ctx.stroke();
        ctx.setLineDash([]);

        ctx.strokeStyle = '#fafafa';
        ctx.lineWidth = 2.4;
        ctx.beginPath();
        pathHistory.forEach((pt, idx) => {
          let pr = projPlot(pt.x * scaleXY, pt.y * scaleXY, pt.z * scaleZ);
          if (idx === 0) ctx.moveTo(pr.x, pr.y); else ctx.lineTo(pr.x, pr.y);
        });
        ctx.stroke();
      }

      let last = pathHistory[pathHistory.length - 1];
      let prAir = projPlot(last.x * scaleXY, last.y * scaleXY, last.z * scaleZ);
      let prGnd = projPlot(last.x * scaleXY, last.y * scaleXY, 0);

      ctx.strokeStyle = '#52525b';
      ctx.setLineDash([2, 2]);
      ctx.beginPath(); ctx.moveTo(prAir.x, prAir.y); ctx.lineTo(prGnd.x, prGnd.y); ctx.stroke();
      ctx.setLineDash([]);

      ctx.fillStyle = '#22c55e';
      ctx.beginPath(); ctx.arc(prAir.x, prAir.y, 4.5, 0, Math.PI * 2); ctx.fill();
    }

    function updateChecklist(st) {
      for (let i = 0; i < 4; i++) {
        let row = document.getElementById('step-' + i);
        let pill = document.getElementById('pill-' + i);
        row.className = 'chk-item';
        if (i < st) {
          row.classList.add('chk-done');
          pill.className = 'pill pill-ok';
          pill.innerText = 'COMPLETE';
        } else if (i === st) {
          row.classList.add('chk-active');
          pill.className = 'pill pill-act';
          pill.innerText = 'ACTIVE';
        } else {
          pill.className = 'pill pill-wait';
          pill.innerText = 'STANDBY';
        }
      }
    }

    function formatMET(ms, st) {
      if (st === 0) return "T - 00:00.0";
      let totalSec = ms / 1000;
      let mins = Math.floor(totalSec / 60);
      let secs = (totalSec % 60).toFixed(1);
      return "T + " + String(mins).padStart(2, '0') + ":" + String(secs).padStart(4, '0');
    }

    setInterval(function() {
      fetch('/data', {
        headers: { 'X-Zero-Token': API_TOKEN }
      }).then(r => r.json()).then(data => {
        telem = data;
        document.getElementById('alt').innerText = data.alt.toFixed(1);
        document.getElementById('vz').innerText = data.vz.toFixed(1);
        document.getElementById('max-alt').innerText = data.maxAlt.toFixed(1);
        document.getElementById('max-vz').innerText = data.maxVz.toFixed(1);
        document.getElementById('g-now').innerText = data.g.toFixed(2);
        document.getElementById('max-g').innerText = data.maxG.toFixed(2) + 'G';
        document.getElementById('temp').innerText = data.temp.toFixed(1);
        document.getElementById('hum').innerText = Math.round(data.hum);
        document.getElementById('ax').innerText = data.ax.toFixed(1);
        document.getElementById('ay').innerText = data.ay.toFixed(1);
        document.getElementById('press').innerText = Math.round(data.press);
        document.getElementById('lat').innerText = data.lat.toFixed(6);
        document.getElementById('lng').innerText = data.lng.toFixed(6);
        document.getElementById('sats').innerText = data.sats;
        document.getElementById('fix-lbl').innerText = data.fix ? " LOCK" : " HELD";

        updateHealthBanner();

        const zBtn = document.getElementById('zero-btn');
        const zSub = document.getElementById('zero-sub');
        if (data.state !== 0) {
          zBtn.disabled = true;
          zSub.innerText = "LOCKED DURING FLIGHT";
        } else {
          zBtn.disabled = false;
          zSub.innerText = "RESET BARO & INERTIAL ORIGIN";
        }

        let totalTilt = Math.hypot(data.pitch, data.roll);
        document.getElementById('tilt-badge').innerText = `TILT: ${totalTilt.toFixed(1)}°`;
        document.getElementById('pitch-val').innerText = `${data.pitch.toFixed(1)}°`;
        document.getElementById('roll-val').innerText = `${data.roll.toFixed(1)}°`;
        let hdg = ((data.yaw % 360) + 360) % 360;
        document.getElementById('yaw-val').innerText = `${hdg.toFixed(0)}°`;

        let downrange = Math.hypot(data.px, data.py);
        let slantRange = Math.hypot(downrange, data.alt);
        document.getElementById('px-val').innerText = `${data.px.toFixed(1)} m`;
        document.getElementById('py-val').innerText = `${data.py.toFixed(1)} m`;
        document.getElementById('pz-val').innerText = `${data.alt.toFixed(1)} m`;
        document.getElementById('dr-val').innerText = `${downrange.toFixed(1)} m`;
        document.getElementById('range-badge').innerText = `SLANT RANGE: ${slantRange.toFixed(1)}m`;

        document.getElementById('met').innerText = formatMET(data.met, data.state);

        const phases = ["PAD STANDBY", "POWERED ASCENT", "APOGEE / DESCENT", "TOUCHDOWN"];
        document.getElementById('phase-txt').innerText = phases[data.state] || "PAD STANDBY";
        updateChecklist(data.state);

        let prev = pathHistory[pathHistory.length - 1];
        if (Math.hypot(data.px - prev.x, data.py - prev.y, data.alt - prev.z) > 0.05) {
          pathHistory.push({x: data.px, y: data.py, z: data.alt});
          if (pathHistory.length > 400) pathHistory.shift();
        }

        drawAttitudeAxes();
        drawTrajectoryAxes();
      });
    }, 150);
  </script>
</body>
</html>
)rawliteral";

// ============================================================================
// HTTP ENDPOINT HANDLERS
// ============================================================================
void handleRoot() {
  server.send(200, "text/html", index_html);
}

void handleZero() {
  if (!isAuthenticated()) {
    server.send(403, "text/plain", "FORBIDDEN");
    return;
  }
  if (flightState != STATE_STANDBY) {
    server.send(409, "text/plain", "LOCKED IN FLIGHT");
    return;
  }
  uint32_t nowMs = millis();
  if (lastZeroMs != 0 && (nowMs - lastZeroMs) < ZERO_COOLDOWN_MS) {
    server.send(429, "text/plain", "RATE LIMITED");
    return;
  }
  lastZeroMs = nowMs;

  if (bmeOk) {
    groundPressureHpa = bme.readPressure() / 100.0f;
  }
  posX = posY = posZ = prevPosZ = 0.0f;
  velX = velY = velZ = 0.0f;
  yaw = 0.0f;
  maxAltitude = 0.0f;
  maxVelocityZ = 0.0f;
  maxGForce = 1.0f;
  launchSampleCnt = 0;
  hasOrigin = false;

  if (gps.location.isValid()) {
    originLat = gps.location.lat();
    originLng = gps.location.lng();
    lastValidLat = originLat;
    lastValidLng = originLng;
    hasOrigin = true;
  }

  Serial.println(">> [CMD] SENSORS ZEROED // RAW DRIFT LOGGING");
  server.send(200, "text/plain", "BASELINE ZEROED");
}

void handleDownload() {
  if (!isAuthenticated()) {
    server.send(403, "text/plain", "FORBIDDEN");
    return;
  }
  if (flightState == STATE_FLIGHT || flightState == STATE_APOGEE) {
    server.send(409, "text/plain", "LOCKED IN FLIGHT");
    return;
  }
  // Optional ?n=1..99 selects an earlier flight; default is the current log
  String logFile = currentLogFile;
  if (server.hasArg("n")) {
    char fname[24];
    snprintf(fname, sizeof(fname), "/flight_%02d.csv", (int)server.arg("n").toInt());
    logFile = fname;
  }
  if (!sdOk || !SD.exists(logFile)) {
    server.send(404, "text/plain", "No flight log found on SD card.");
    return;
  }
  if (logLen > 0) {
    File f = SD.open(currentLogFile, FILE_APPEND);
    if (f) {
      size_t written = f.write((const uint8_t*)logBuf, logLen);
      f.flush();
      f.close();
      if (written != logLen) sdError = true;
    } else {
      sdError = true;
    }
    logLen = 0;
  }
  File f = SD.open(logFile, FILE_READ);
  if (!f) {
    server.send(500, "text/plain", "Could not open flight log.");
    return;
  }
  // Send in chunks so a long download keeps feeding the watchdog
  server.setContentLength(f.size());
  server.send(200, "text/csv", "");
  static uint8_t chunk[1024];
  size_t n;
  while ((n = f.read(chunk, sizeof(chunk))) > 0) {
    if (server.client().write(chunk, n) != n) break;
    esp_task_wdt_reset();
    delay(1);
  }
  f.close();
}

void handleData() {
  if (!isAuthenticated()) {
    server.send(403, "text/plain", "FORBIDDEN");
    return;
  }

  uint32_t met = 0;
  if (flightState == STATE_FLIGHT || flightState == STATE_APOGEE) {
    met = millis() - launchMs;
  } else if (flightState == STATE_LANDED) {
    met = touchdownMs - launchMs;
  }

  char buf[512];
  snprintf(buf, sizeof(buf),
    "{\"alt\":%.1f,\"vz\":%.1f,\"g\":%.2f,\"ax\":%.1f,\"ay\":%.1f,\"pitch\":%.1f,\"roll\":%.1f,\"yaw\":%.1f,"
    "\"px\":%.1f,\"py\":%.1f,\"lat\":%.6f,\"lng\":%.6f,\"sats\":%d,\"fix\":%s,"
    "\"state\":%u,\"met\":%lu,\"maxAlt\":%.1f,\"maxVz\":%.1f,\"maxG\":%.2f,\"temp\":%.1f,\"hum\":%.0f,\"press\":%.1f,\"sdErr\":%s,"
    "\"sdOk\":%s,\"bmeOk\":%s,\"imuOk\":%s,\"log\":%d}",
    posZ, velZ, totalG, bodyAx, bodyAy, pitch, roll, yaw,
    posX, posY, lastValidLat, lastValidLng, currentSats,
    gpsFix ? "true" : "false",
    (unsigned)flightState, (unsigned long)met, maxAltitude, maxVelocityZ, maxGForce,
    tempC, humidityPct, currentPressureHpa, sdError ? "true" : "false",
    sdOk ? "true" : "false", bmeOk ? "true" : "false", imuOk ? "true" : "false",
    (int)currentLogFile.substring(8, 10).toInt());
  server.send(200, "application/json", buf);
}

// ============================================================================
// MODULAR FLIGHT COMPUTER SUBSYSTEMS
// ============================================================================

void readSensors(float dt) {
  if (bmeOk) {
    prevPosZ = posZ;
    currentPressureHpa = bme.readPressure() / 100.0f;
    posZ = bme.readAltitude(groundPressureHpa);
    velZ = (posZ - prevPosZ) / dt;
    tempC = bme.readTemperature();
    humidityPct = bme.readHumidity();
  }

  if (imuOk) {
    xyzFloat accel = myMPU6500.getGValues();
    xyzFloat gyr   = myMPU6500.getGyrValues();

    bodyAx = accel.x * GRAVITY_MS2;
    bodyAy = accel.y * GRAVITY_MS2;
    bodyAz = accel.z * GRAVITY_MS2;
    totalG = sqrtf(accel.x * accel.x + accel.y * accel.y + accel.z * accel.z);

    float accelRoll  = atan2f(accel.y, accel.z) * RAD_TO_DEG;
    float accelPitch = atan2f(-accel.x, sqrtf(accel.y * accel.y + accel.z * accel.z)) * RAD_TO_DEG;

    // In flight the accelerometer reads thrust and drag, not gravity, so use the gyro alone
    if (flightState == STATE_FLIGHT || flightState == STATE_APOGEE) {
      roll  += gyr.x * dt;
      pitch += gyr.y * dt;
    } else {
      roll  = COMP_FILTER_GYRO_WEIGHT * (roll  + gyr.x * dt) + COMP_FILTER_ACCEL_WEIGHT * accelRoll;
      pitch = COMP_FILTER_GYRO_WEIGHT * (pitch + gyr.y * dt) + COMP_FILTER_ACCEL_WEIGHT * accelPitch;
    }

    if (fabsf(gyr.z) > GYRO_YAW_DEADBAND_DPS) {
      yaw += gyr.z * dt;
      if (yaw > 180.0f)  yaw -= 360.0f;
      if (yaw < -180.0f) yaw += 360.0f;
    }

    float pitchRad = pitch * DEG_TO_RAD;
    float rollRad  = roll * DEG_TO_RAD;
    float earthAz  = (-sinf(pitchRad) * bodyAx) +
                     (sinf(rollRad) * cosf(pitchRad) * bodyAy) +
                     (cosf(rollRad) * cosf(pitchRad) * bodyAz);
    netVerticalAccel = earthAz - GRAVITY_MS2;
  }
}

void updateLaunchDetection() {
  if (flightState != STATE_STANDBY) return;

  bool verticalSpike = imuOk && (netVerticalAccel > LAUNCH_ACCEL_THRESH_MS2);
  bool baroClimb     = bmeOk && (posZ > LAUNCH_ALT_BACKUP_M) && (velZ > LAUNCH_VZ_BACKUP_MS);

  if (verticalSpike || baroClimb) {
    launchSampleCnt++;
    if (launchSampleCnt >= LAUNCH_CONFIRM_SAMPLES) {
      flightState = STATE_FLIGHT;
      launchMs = millis();
      Serial.println(">> [EVENT] LIFTOFF CONFIRMED");
    }
  } else {
    launchSampleCnt = 0;
  }
}

void updateDeadReckoning(float dt) {
  if (!imuOk) return;
  if (flightState == STATE_LANDED) return;

  // Strip gravity tilt projection from horizontal body axes (raw, no deadband)
  float pitchRad = pitch * DEG_TO_RAD;
  float rollRad  = roll * DEG_TO_RAD;
  rawLinAx = bodyAx + GRAVITY_MS2 * sinf(pitchRad);
  rawLinAy = bodyAy - GRAVITY_MS2 * sinf(rollRad) * cosf(pitchRad);

  if (fabsf(rawLinAx) < ACCEL_NOISE_FLOOR_MS2) rawLinAx = 0.0f;
  if (fabsf(rawLinAy) < ACCEL_NOISE_FLOOR_MS2) rawLinAy = 0.0f;

  // Rotate linear acceleration into Earth X/Y frame via yaw
  float yawRad = yaw * DEG_TO_RAD;
  float earthAx = rawLinAx * cosf(yawRad) - rawLinAy * sinf(yawRad);
  float earthAy = rawLinAx * sinf(yawRad) + rawLinAy * cosf(yawRad);

  velX += earthAx * dt;
  velY += earthAy * dt;
  posX += velX * dt;
  posY += velY * dt;
}

void updateGPSFusion() {
  bool newFix = gps.location.isValid() && gps.location.age() < GPS_MAX_AGE_MS;
  gpsFix = newFix;

  if (newFix) {
    lastValidLat = gps.location.lat();
    lastValidLng = gps.location.lng();
    currentSats  = gps.satellites.value();

    if (!hasOrigin) {
      originLat = lastValidLat;
      originLng = lastValidLng;
      hasOrigin = true;
    }

    float gpsX = (lastValidLng - originLng) * METERS_PER_DEG_LAT * cosf((float)lastValidLat * DEG_TO_RAD);
    float gpsY = (lastValidLat - originLat) * METERS_PER_DEG_LAT;

    posX = GPS_FUSION_ALPHA * gpsX + (1.0f - GPS_FUSION_ALPHA) * posX;
    posY = GPS_FUSION_ALPHA * gpsY + (1.0f - GPS_FUSION_ALPHA) * posY;

    static uint32_t lastFlashSaveMs = 0;
    if ((flightState == STATE_APOGEE || flightState == STATE_LANDED) &&
        (millis() - lastFlashSaveMs > 5000)) {
      prefs.putDouble("lat", lastValidLat);
      prefs.putDouble("lng", lastValidLng);
      lastFlashSaveMs = millis();
    }
  } else {
    currentSats = 0;
  }
}

void updateFlightState() {
  if (flightState == STATE_FLIGHT) {
    if (posZ > maxAltitude)   maxAltitude  = posZ;
    if (velZ > maxVelocityZ)  maxVelocityZ = velZ;
    if (totalG > maxGForce)   maxGForce    = totalG;

    if (maxAltitude > APOGEE_MIN_ALT_M && velZ < APOGEE_DESCENT_VZ_MS) {
      flightState = STATE_APOGEE;
      Serial.printf(">> [EVENT] APOGEE DETECTED AT %.1f m\n", maxAltitude);
    }
  } else if (flightState == STATE_APOGEE) {
    if (posZ > maxAltitude) maxAltitude = posZ;

    bool isStillG  = !imuOk || (fabsf(totalG - 1.0f) < LANDED_G_TOLERANCE);
    bool isStillAlt = !bmeOk || stillStartMs == 0 || (fabsf(posZ - stillRefAlt) < LANDED_ALT_TOLERANCE_M);

    if (isStillG && isStillAlt) {
      if (stillStartMs == 0) {
        stillStartMs = millis();
        stillRefAlt = posZ;
      }
      if (millis() - stillStartMs > LANDING_STILL_MS) {
        flightState = STATE_LANDED;
        touchdownMs = millis();
        Serial.println(">> [EVENT] TOUCHDOWN CONFIRMED");
      }
    } else {
      stillStartMs = 0;
    }
  }
}

void logTelemetryRow(uint32_t nowMs) {
  if (!sdOk) return;

  char latStr[16] = "";
  char lngStr[16] = "";
  if (gpsFix) {
    snprintf(latStr, sizeof(latStr), "%.6f", lastValidLat);
    snprintf(lngStr, sizeof(lngStr), "%.6f", lastValidLng);
  }

  size_t rem = LOG_BUF_SIZE - logLen;
  if (rem > 1) {
    int n = snprintf(logBuf + logLen, rem,
                     "%lu,%u,%s,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.1f,%.1f,%.1f,%.1f,%.0f\n",
                     (unsigned long)nowMs, (unsigned)flightState, latStr, lngStr,
                     posX, posY, posZ, velZ, totalG,
                     rawLinAx, rawLinAy, pitch, roll, yaw, tempC, humidityPct);
    if (n > 0) {
      if ((size_t)n < rem) {
        logLen += (size_t)n;
      } else {
        logLen = LOG_BUF_SIZE - 1;
        logBuf[logLen] = '\0';
      }
    }
  }

  if (logLen > 0 && ((nowMs - lastLogFlushMs >= LOG_FLUSH_INTERVAL_MS) || (logLen >= LOG_BUF_SIZE - 130))) {
    File f = SD.open(currentLogFile, FILE_APPEND);
    if (f) {
      size_t written = f.write((const uint8_t*)logBuf, logLen);
      f.flush();
      f.close();
      if (written != logLen) sdError = true;
    } else {
      sdError = true;
    }
    logLen = 0;
    lastLogFlushMs = nowMs;
  }
}

// ============================================================================
// SETUP & MAIN LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(400);

  esp_task_wdt_config_t wdtConfig = {
    .timeout_ms = WDT_TIMEOUT_SEC * 1000,
    .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
    .trigger_panic = true
  };
  esp_task_wdt_reconfigure(&wdtConfig);
  esp_task_wdt_add(NULL);

  prefs.begin("rocket", false);
  lastValidLat = prefs.getDouble("lat", 0.0);
  lastValidLng = prefs.getDouble("lng", 0.0);

  // Initialize I2C at 100kHz
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);
  delay(150);

  // Ping both I2C addresses to wake devices cleanly
  Wire.beginTransmission(BME280_ADDR);
  Wire.endTransmission();
  Wire.beginTransmission(MPU6500_ADDR);
  Wire.endTransmission();
  delay(50);

  Serial2.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  setGPSAirborneMode();

  if (bme.begin(BME280_ADDR, &Wire)) {
    bmeOk = true;
    // FILTER_OFF gives raw unfiltered barometric altitude for drift analysis
    bme.setSampling(Adafruit_BME280::MODE_NORMAL,
                    Adafruit_BME280::SAMPLING_X2,
                    Adafruit_BME280::SAMPLING_X16,
                    Adafruit_BME280::SAMPLING_X1,
                    Adafruit_BME280::FILTER_OFF,
                    Adafruit_BME280::STANDBY_MS_0_5);
    groundPressureHpa = bme.readPressure() / 100.0f;
    Serial.println("[OK] BME280 Barometer initialized (RAW FILTER_OFF).");
  } else {
    Serial.println("[WARN] BME280 init failed at 0x76.");
  }

  if (myMPU6500.init()) {
    imuOk = true;
    Serial.println("[CAL] Keep rocket still for 1.5s...");
    delay(1500);
    myMPU6500.autoOffsets();
    myMPU6500.setSampleRateDivider(5);
    myMPU6500.setAccRange(MPU6500_ACC_RANGE_16G);
    myMPU6500.setGyrRange(MPU6500_GYRO_RANGE_1000);
    Serial.println("[OK] MPU-6500 16G IMU initialized (RAW NO-DEADBAND).");
  } else {
    Serial.println("[WARN] MPU-6500 init failed at 0x68.");
  }

  // Initialize SD at 4 MHz on VSPI
  if (SD.begin(SD_CS_PIN, SPI, 4000000)) {
    sdOk = true;
    currentLogFile = getNextLogFilename();
    File f = SD.open(currentLogFile, FILE_WRITE);
    if (f) {
      f.println("t_ms,state,lat,lng,pos_x_m,pos_y_m,alt_m,vz_ms,total_g,lin_ax,lin_ay,pitch_deg,roll_deg,yaw_deg,temp_c,humidity_pct");
      f.flush();
      f.close();
      Serial.println("[OK] Logging raw telemetry to: " + currentLogFile);
    } else {
      sdError = true;
      Serial.println("[ERR] SD card mounted, but file creation failed.");
    }
  } else {
    Serial.println("[WARN] MicroSD card not detected on CS GPIO 5.");
  }

  const char* headerKeys[] = {"X-Zero-Token"};
  server.collectHeaders(headerKeys, 1);

  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/zero", HTTP_POST, handleZero);
  server.on("/download", handleDownload);
  server.begin();

  lastSensorUs = micros();
  lastSerialMs = millis();
  Serial.println("[ONLINE] Mission Control ready at http://192.168.4.1");
}

void loop() {
  esp_task_wdt_reset();
  server.handleClient();

  while (Serial2.available() > 0) {
    gps.encode(Serial2.read());
  }

  uint32_t nowUs = micros();
  uint32_t elapsedUs = microsDelta(nowUs, lastSensorUs);

  if (elapsedUs >= SENSOR_INTERVAL_US) {
    float dt = elapsedUs / 1e6f;
    if (dt > 0.5f) dt = 0.05f;
    lastSensorUs = nowUs;

    readSensors(dt);
    updateLaunchDetection();
    updateDeadReckoning(dt);
    updateGPSFusion();
    updateFlightState();
    logTelemetryRow(millis());
  }

  uint32_t nowMs = millis();
  if (nowMs - lastSerialMs >= SERIAL_INTERVAL_MS) {
    lastSerialMs = nowMs;
    const char* stateNames[] = {"STANDBY", "FLIGHT", "APOGEE", "LANDED"};
    Serial.printf("[%s] Pos: %.1f,%.1f,%.1fm | LinA: %.2f,%.2f | P/R/Y: %.1f/%.1f/%.1f | GPS: %d sats%s\n",
                  stateNames[flightState], posX, posY, posZ, rawLinAx, rawLinAy,
                  pitch, roll, yaw, currentSats,
                  sdError ? " [SD_ERR]" : "");
  }
}