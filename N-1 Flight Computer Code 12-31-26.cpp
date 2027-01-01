#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <TinyGPSPlus.h>
#include <cmath>

// The same code runs on two boards. The choice under Tools > Board picks which one:
//   ESP32 Dev Module    the hand-wired modules (MPU-6500, BME280, NEO-6M)
//   ESP32C3 Dev Module  the custom circuit board in pcb/
#if CONFIG_IDF_TARGET_ESP32C3
#define CUSTOM_PCB 1
#else
#define CUSTOM_PCB 0
#endif

#if CUSTOM_PCB
#include <RadioLib.h>
#if !ARDUINO_USB_CDC_ON_BOOT
#error "Set Tools > USB CDC On Boot to Enabled. The GPS uses the pins Serial would take otherwise."
#endif
#if RADIOLIB_VERSION_MAJOR < 8
#error "Update the RadioLib library to version 8 or newer."
#endif
#else
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#endif

// ============================================================================
// CONFIGURATION & NAMED CONSTANTS
// ============================================================================
const char* AP_SSID        = "ESP32-7F3A";
const char* AP_PASS        = "RktCtrl#2026!"; // WPA2, >= 8 chars
const char* AUTH_TOKEN     = "MsnCtrl99";     // Required via X-Zero-Token header

// Hardware Pins
#if CUSTOM_PCB
constexpr uint8_t I2C_SDA_PIN    = 0;
constexpr uint8_t I2C_SCL_PIN    = 2;
constexpr uint32_t I2C_HZ        = 400000;
constexpr uint8_t GPS_RX_PIN     = 20;
constexpr uint8_t GPS_TX_PIN     = 21;
constexpr uint8_t SPI_SCK_PIN    = 10;
constexpr uint8_t SPI_MISO_PIN   = 3;
constexpr uint8_t SPI_MOSI_PIN   = 7;
constexpr uint8_t SD_CS_PIN      = 9;               // Also the BOOT button
constexpr uint8_t LORA_CS_PIN    = 8;
constexpr uint8_t LORA_BUSY_PIN  = 5;
constexpr uint8_t BUZZER_PIN     = 1;
constexpr uint32_t BUZZER_HZ     = 4000;            // Where the MLT-5030 is loudest
constexpr uint8_t BATTERY_PIN    = 4;
constexpr float   BATTERY_DIVIDER = 2.0f;           // The pin sees half the battery voltage
HardwareSerial& gpsSerial = Serial1;
#else
constexpr uint8_t I2C_SDA_PIN    = 21;
constexpr uint8_t I2C_SCL_PIN    = 22;
constexpr uint32_t I2C_HZ        = 100000;
constexpr uint8_t GPS_RX_PIN     = 16;
constexpr uint8_t GPS_TX_PIN     = 17;
constexpr uint8_t SPI_SCK_PIN    = 18;
constexpr uint8_t SPI_MISO_PIN   = 19;
constexpr uint8_t SPI_MOSI_PIN   = 23;
constexpr uint8_t SD_CS_PIN      = 5;
constexpr uint8_t STATUS_LED_PIN = 2;               // On-board blue LED (DevKit V1)
HardwareSerial& gpsSerial = Serial2;
#endif
constexpr BaseType_t APP_CORE    = portNUM_PROCESSORS - 1;   // Wi-Fi keeps core 0 where there are two

// Timing & Watchdog Constants
constexpr uint32_t WDT_TIMEOUT_SEC       = 15;      // Must exceed the ~10s a stalled Wi-Fi write can block
constexpr uint32_t SENSOR_INTERVAL_MS    = 10;      // 100 Hz sensor task
constexpr uint8_t  BARO_EVERY_N          = 5;       // 20 Hz: a BME280 reading takes ~46 ms at x16, an HP203B one ~33 ms
constexpr uint8_t  GPS_EVERY_N           = 5;       // 20 Hz position blend
constexpr uint32_t SERIAL_INTERVAL_MS    = 250;     // 4 Hz Serial Monitor
constexpr uint32_t SENSOR_WAIT_MS        = 5000;    // How long startup waits for both sensors
constexpr uint32_t SENSOR_RETRY_MS       = 3000;    // Then how often it looks again on the pad
constexpr uint32_t FLIGHT_LOSS_MS        = 150;     // In flight, a shorter dropout is ridden out
constexpr uint32_t LOG_FLUSH_INTERVAL_MS = 1000;    // 1 Hz SD card flush
constexpr uint32_t ZERO_COOLDOWN_MS      = 5000;    // 5s rate limit on /zero
constexpr uint32_t GPS_MAX_AGE_MS        = 2000;
constexpr uint32_t LANDING_STILL_MS      = 3000;

// Raw Sensor Constants (No Smoothing / No Deadbands)
constexpr float GRAVITY_MS2              = 9.81f;
constexpr float GPS_FUSION_ALPHA         = 0.50f;   // 50/50 raw blend so both GPS & IMU drift show
constexpr float LAUNCH_ACCEL_THRESH_MS2  = 7.5f;
constexpr float LAUNCH_ALT_BACKUP_M      = 4.0f;
constexpr float LAUNCH_VZ_BACKUP_MS      = 8.0f;    // Rejects pad pressure drift and carrying the rocket uphill
constexpr uint8_t LAUNCH_CONFIRM_SAMPLES = 20;      // 0.2 s at 100 Hz
constexpr float APOGEE_MIN_ALT_M         = 5.0f;
constexpr float LANDED_G_TOLERANCE       = 0.15f;
constexpr float LANDED_ALT_TOLERANCE_M   = 1.0f;
constexpr float METERS_PER_DEG_LAT       = 111320.0f;

// Flight Analysis Constants
// Which sensor axis points at the nose: 0 = X, 1 = Y, 2 = Z; negative if its arrow points at the tail.
// In the printed enclosure the MPU-6500 lies flat with its chip facing the nose: +Z.
// On the custom board it is +Y.
constexpr uint8_t MOUNT_UP_AXIS          = CUSTOM_PCB ? 1 : 2;
constexpr bool  MOUNT_UP_NEGATIVE        = false;
constexpr float LAUNCH_ROD_M             = 1.0f;    // Set to your launch rod length
constexpr float PAD_MAX_TILT_DEG         = 30.0f;   // Model rocket safety code limit
constexpr float PAD_TRACK_SEC            = 10.0f;   // How slowly the pad altitude follows pressure drift
constexpr float BARO_NOISE_M             = 0.4f;
constexpr float BARO_GATE_M              = 15.0f;   // Bigger jumps are treated as ejection pressure spikes
constexpr float ATTITUDE_LEVEL_GAIN      = 1.0f;    // Pull towards gravity while at rest, 1/s
constexpr float CAL_MAX_OFFSET_G         = 0.25f;
constexpr float CAL_MAX_GYRO_DPS         = 20.0f;
constexpr float ACCEL_CLIP_G             = 15.8f;
constexpr float BATTERY_LOW_V            = 3.6f;    // Not ready to fly below this
constexpr float MAG_DECLINATION_DEG      = 0.0f;    // True north minus magnetic north at your field, east positive
constexpr float EJECT_JUMP_G             = 3.0f;    // Estimate: tune from the first few flight logs
constexpr float FAST_DESCENT_MS          = 15.0f;   // Faster than this means no working parachute
constexpr float LANDED_SPIN_DPS          = 20.0f;
constexpr int32_t CHUTE_OPEN_MS          = 2000;
constexpr int32_t FALSE_LAUNCH_MS        = 3000;    // Still under 5 m by now: it was only a knock
constexpr uint32_t LANDING_ALT_STILL_MS  = 15000;
constexpr uint8_t BURNOUT_CONFIRM_SAMPLES = 5;
constexpr uint8_t APOGEE_CONFIRM_SAMPLES  = 10;

// Logging Constants
constexpr size_t LOG_QUEUE_ROWS          = 256;     // ~2.5 s, rides out slow SD writes
constexpr size_t PRELAUNCH_ROWS          = 100;     // 1 s kept from before launch
constexpr size_t LOG_ROW_MAX             = 400;
constexpr uint16_t TRACE_MAX             = 600;
const char* SUMMARY_FILE                 = "/flights.csv";

// ============================================================================
// GLOBAL OBJECTS & STATE
// ============================================================================
WebServer server(80);
Preferences prefs;
uint8_t imuAddr = 0;      // Set by the startup scan
uint8_t bmeAddr = 0;
TinyGPSPlus gps;

enum FlightState : uint8_t {
  STATE_STANDBY = 0,
  STATE_FLIGHT  = 1,
  STATE_APOGEE  = 2,
  STATE_LANDED  = 3
};
volatile FlightState flightState = STATE_STANDBY;

// Soft-fail hardware health flags
bool bmeOk   = false;
bool imuOk   = false;
bool sdOk    = false;
bool sdError = false;

String currentLogFile = "/flight_01.csv";
uint16_t logNumber = 1;

// Timers
uint32_t lastSerialMs    = 0;
uint32_t lastLogFlushMs  = 0;
uint32_t lastZeroMs      = 0;
uint32_t launchMs        = 0;
uint32_t stillStartMs    = 0;
float    stillRefAlt     = 0.0f;
uint8_t  launchSampleCnt = 0;

// Barometric & Environmental State
float groundPressureHpa  = 1013.25f;
float currentPressureHpa = 1013.25f;
float tempC              = 0.0f;
float humidityPct        = 0.0f;
float batteryV           = 0.0f;  // Stays 0 on a board that cannot measure it
volatile int8_t magState = CUSTOM_PCB ? 0 : -1;     // 2 = calibrated, 1 = needs turning, 0 = fault, -1 = no compass on this board
volatile bool magSave    = false;
volatile int8_t radioState = CUSTOM_PCB ? 0 : -1;   // 1 = sending, 0 = fault, -1 = no radio on this board

// Position, Velocity & Inertial State
float posX = 0.0f, posY = 0.0f, posZ = 0.0f;
float prevPosZ = 0.0f;
float velX = 0.0f, velY = 0.0f, velZ = 0.0f;
float bodyAx = 0.0f, bodyAy = 0.0f, bodyAz = GRAVITY_MS2;
float rawLinAx = 0.0f, rawLinAy = 0.0f;
float netVerticalAccel = 0.0f;
float totalG = 1.0f;
float pitch = 0.0f, roll = 0.0f, yaw = 0.0f;

struct Vec3 { float x, y, z; };
Vec3 accOffset = {0, 0, 0}, gyrOffset = {0, 0, 0};   // g and deg/s, subtracted from every reading
Vec3 magOffset = {0, 0, 0};                          // Field of the rocket itself, in gauss

// Calibration & connection health
bool calOk         = false;
bool imuCalibrated = false;
bool imuReadOk     = true;    // The last reading arrived
bool baroZeroed    = false;
volatile uint16_t imuDrops = 0, baroDrops = 0, sdDrops = 0;   // Times a working part stopped answering; ZERO clears them
volatile bool zeroRequested = false;

// Attitude quaternion (body to level frame) & filtered vertical motion
float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
float gyroX = 0.0f, gyroY = 0.0f, gyroZ = 0.0f;
float tiltDeg = 0.0f;
bool  attitudeValid = true;
bool  baroNew = false;
float kfH = 0.0f, kfV = 0.0f;
float kfP00 = 1.0f, kfP01 = 0.0f, kfP11 = 1.0f;
float padAlt = 0.0f;
float aglM = 0.0f;            // Filtered height above the pad
float predictedApogee = 0.0f;
float predictedCoastSec = 0.0f;   // Time left to natural apogee

// Flight analysis. Plain data, so it can be stored in flash as is. Times are ms after launch, 0 = not seen.
constexpr uint8_t FLAG_ACCEL_CLIPPED = 1;
constexpr uint8_t FLAG_FAST_DESCENT  = 2;
constexpr uint8_t FLAG_NO_IMU        = 4;   // These two are per log row
constexpr uint8_t FLAG_NO_BARO       = 8;
struct FlightReport {
  float maxAlt, maxVz, maxG, maxMach, maxQPa, rodExitSpeed, maxSpinDps, burnoutAlt, burnoutTilt, bestDelay;
  float descentRate, driftSpeed, driftDeg, landDist, landDeg;
  int32_t burnoutMs, apogeeMs, ejectMs, landMs;
  double lat, lng;
  uint16_t logNum;
  uint8_t flags, resets;
};
FlightReport rpt = {};
FlightReport lastReport = {};   // Previous flight, reloaded from flash at power-up
float    rodV = 0.0f, rodH = 0.0f;
float    padTempC = 15.0f, padDensity = 1.225f;
float    slowG = 1.0f;
uint8_t  burnoutCnt = 0, apogeeCnt = 0;
int32_t  chuteRefMs = 0;
float    chuteRefAlt = 0.0f;
uint32_t altStillStartMs = 0;
float    altStillRef = 0.0f;
bool     apogeeHadFix = false;
double   apogeeLat = 0.0, apogeeLng = 0.0;

struct TracePoint { uint32_t ms; float alt, vz, g; };
TracePoint trace[TRACE_MAX];
uint16_t traceLen = 0;
uint16_t traceEvery = 10;

// One sample of everything that is logged
struct LogRow {
  uint32_t ms, met;
  uint8_t state, flags;
  bool burnout, ejected;
  bool fix, calOk;
  int sats;
  double lat, lng;
  float posX, posY, rawAlt, rawVz, agl, vz, predicted, totalG, linAx, linAy;
  float ax, ay, az, gx, gy, gz, pitch, roll, yaw, tilt;
  float tempC, humidity, pressure, density, gpsAlt, gpsSpeed, hdop, battV, heading;
};
struct Telemetry : LogRow {     // What the web page and status light see
  FlightReport rpt;
};
#if CUSTOM_PCB
// Must match ground-station/ground-station.ino
struct __attribute__((packed)) RadioPacket {
  uint8_t  magic, version;
  uint16_t seq;
  uint32_t metMs;
  uint8_t  state, status, flags, sats;      // status: 1 IMU, 2 barometer, 4 SD, 8 GPS fix, 16 ready, 32 burnout, 64 ejected
  float    alt, vz, g, maxAlt;
  int16_t  tiltDeg, headingDeg, tempC10;    // Heading is where the nose leans, -1 = not known
  uint16_t battMv;
  int32_t  lat, lng;                        // 1e-7 degrees, last known position
  float    gpsAlt;
};
#endif
Telemetry telem = {};
portMUX_TYPE telemMux = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t logQueue = nullptr;
volatile uint32_t droppedRows = 0;

struct ResumePoint {
  uint32_t magic, metMs;
  uint8_t state;
  bool hasOrigin, calOk;
  Vec3 accOffset, gyrOffset;
  float groundPressureHpa, padAlt, kfV, padTempC, padDensity;
  double originLat, originLng;
  FlightReport rpt;
};
constexpr uint32_t RESUME_MAGIC = 0x4E315246;
RTC_NOINIT_ATTR ResumePoint resume;

// GPS & Non-Volatile Recovery Beacon
bool   hasOrigin    = false;
bool   gpsFix       = false;
double originLat    = 0.0, originLng    = 0.0;
double lastValidLat = 0.0, lastValidLng = 0.0;
int    currentSats  = 0;

// Crash-Safe Log Buffer
constexpr size_t LOG_BUF_SIZE = 8192;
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

#if CUSTOM_PCB
// The ATGM336H takes text commands, plus binary ones for the settings that have no text form
void sendPcas(const char* body) {
  uint8_t sum = 0;
  for (const char* c = body; *c; c++) sum ^= *c;
  gpsSerial.printf("$%s*%02X\r\n", body, sum);
}

void setupGps() {
  // CFG-NAVX with only its "motion model" bit set: 7 = airborne, below 4 g
  const uint8_t airborne[] = {
    0xBA, 0xCE, 44, 0, 0x06, 0x07,
    0x01, 0, 0, 0,  7, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0,
    0, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0,  0, 0, 0, 0,
    0x34, 0x00, 0x06, 0x07   // Checksum
  };
  gpsSerial.write(airborne, sizeof(airborne));
  delay(100);
  sendPcas("PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0");   // Only GGA and RMC, so 4 Hz fits in 9600 baud
  delay(100);
  sendPcas("PCAS02,250");               // 4 Hz
}
#else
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
  gpsSerial.write(ubxNav5, sizeof(ubxNav5));
  delay(100);
}

void sendUbx(uint8_t cls, uint8_t id, const uint8_t* payload, uint8_t len) {
  uint8_t head[] = {0xB5, 0x62, cls, id, len, 0x00};
  uint8_t a = 0, b = 0;
  for (uint8_t i = 2; i < 6; i++) { a += head[i]; b += a; }
  for (uint8_t i = 0; i < len; i++) { a += payload[i]; b += a; }
  gpsSerial.write(head, sizeof(head));
  gpsSerial.write(payload, len);
  gpsSerial.write(a);
  gpsSerial.write(b);
  delay(20);
}

// 4 positions a second. The unused sentences are switched off so it still fits in 9600 baud.
void setGPSFastRate() {
  for (uint8_t sentence = 1; sentence <= 5; sentence++) {      // GLL, GSA, GSV, RMC, VTG
    if (sentence == 4) continue;
    const uint8_t msgOff[] = {0xF0, sentence, 0};
    sendUbx(0x06, 0x01, msgOff, sizeof(msgOff));
  }
  const uint8_t rate[] = {0xFA, 0x00, 0x01, 0x00, 0x01, 0x00}; // 250 ms
  sendUbx(0x06, 0x08, rate, sizeof(rate));
}

void setupGps() {
  setGPSAirborneMode();
  setGPSFastRate();
}
#endif

Telemetry latestTelemetry() {
  portENTER_CRITICAL(&telemMux);
  Telemetry t = telem;
  portEXIT_CRITICAL(&telemMux);
  return t;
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
  <meta charset="utf-8">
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
      grid-template-columns: repeat(5, 1fr);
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
    .report-grid { display: grid; grid-template-columns: 0.8fr 1.3fr 1.1fr; gap: 12px; margin-bottom: 12px; }
    @media (max-width: 1050px) { .report-grid { grid-template-columns: 1fr; } }
    .report-grid .screen { justify-content: flex-start; }
    .report-grid canvas { height: 240px; }
    .report-grid .d-num { font-size: 0.95rem; }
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

  <div class="report-grid">
    <div class="screen">
      <div class="screen-hdr"><span>PREFLIGHT</span><span id="go-badge">--</span></div>
      <div class="checklist" id="preflight" style="margin-bottom:0;"></div>
    </div>
    <div class="screen">
      <div class="screen-hdr"><span id="rpt-title">FLIGHT REPORT</span><span id="rpt-warn" style="color:#ef4444;"></span></div>
      <div class="telem-matrix" id="report"></div>
    </div>
    <div class="screen">
      <div class="screen-hdr"><span>FLIGHT PROFILE</span><span id="trace-key"><span style="color:#fafafa;">ALTITUDE</span> <span style="color:#f59e0b;">SPEED</span></span></div>
      <canvas id="traceCanvas" width="480" height="240"></canvas>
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
    <button class="hw-btn" onclick="toggleVoice()">
      <span>VOICE CALLOUTS</span>
      <span class="hw-sub" id="voice-sub">OFF</span>
    </button>
    <div class="hw-btn hw-ok" style="cursor:default;">
      <span>REC LAT: <span id="lat">0.000000</span></span>
      <span class="hw-sub">LAST CONFIRMED GNSS FIX</span>
    </div>
    <div class="hw-btn hw-ok" style="cursor:default;">
      <span>REC LNG: <span id="lng">0.000000</span></span>
      <a class="hw-sub" id="map-link" style="color:#a1a1aa;">OPEN IN MAPS</a>
    </div>
  </div>

  <script>
    const API_TOKEN = "MsnCtrl99";
    const BATTERY_LOW_V = 3.6;
    let telem = { alt:0, vz:0, g:1.0, ax:0, ay:0, pitch:0, roll:0, yaw:0, px:0, py:0, lat:0, lng:0, sats:0, fix:false, state:0, met:0, maxAlt:0, maxVz:0, maxG:1.0, temp:0, hum:0, press:1013, sdErr:false, sdOk:true, bmeOk:true, imuOk:true, log:0, calOk:true, tilt:0, burn:false, eject:false, fast:false, pred:0, rssi:0, hdop:0, density:1.225, dropped:0, imuDrops:0, baroDrops:0, sdDrops:0, batt:0, radio:-1, mag:-1, heading:-1 };
    let pathHistory = [{x:0, y:0, z:0}];

    let voiceOn = false, lastRx = Date.now(), spoken = {}, reportState = -1;

    function toggleVoice() {
      voiceOn = !voiceOn;
      document.getElementById('voice-sub').innerText = voiceOn ? 'ON' : 'OFF';
      if (voiceOn) say('test' + Date.now(), 'Voice callouts on');
    }

    function say(key, text) {
      if (!voiceOn || spoken[key] || !window.speechSynthesis) return;
      spoken[key] = true;
      speechSynthesis.speak(new SpeechSynthesisUtterance(text));
    }

    function callouts(d) {
      if (d.state === 0) { if (spoken.lift) spoken = {}; return; }
      say('lift', 'Liftoff');
      if (d.burn) say('burn', 'Burnout');
      if (d.state >= 2) say('apo', 'Apogee, ' + Math.round(d.maxAlt) + ' meters');
      if (d.eject) say('eject', 'Ejection');
      if (d.fast) say('fast', 'Warning, fast descent');
      if (d.state === 3) say('land', 'Touchdown');
    }

    function cell(label, value, unit) {
      return `<div class="d-cell"><div class="micro-lbl">${label}</div><div class="d-num">${value}<span class="stat-unit">${unit || ''}</span></div></div>`;
    }

    function updatePreflight(d) {
      const densityAlt = 44330.8 * (1 - Math.pow(d.density / 1.225, 0.23497));
      const checks = [
        ['Sensors', d.bmeOk && d.imuOk, d.bmeOk && d.imuOk ? 'OK' : 'MISSING'],
        ['Connections', !(d.imuDrops + d.baroDrops + d.sdDrops), d.imuDrops + d.baroDrops + d.sdDrops ? `DROPPED: IMU ${d.imuDrops}, BARO ${d.baroDrops}, SD ${d.sdDrops}` : 'STEADY'],
        ['SD card', d.sdOk && !d.sdErr, d.sdOk && !d.sdErr ? 'LOG ' + d.log : 'FAULT'],
        ['Calibration', d.calOk, d.calOk ? 'OK' : 'STAND UP, PRESS ZERO'],
        ['Tilt under 30°', d.tilt < 30, d.tilt.toFixed(0) + '°' + (d.tilt < 30 ? '' : ' STAND UP')],
        ...(d.batt > 0.5 ? [['Battery', d.batt >= BATTERY_LOW_V, d.batt.toFixed(2) + ' V' + (d.batt >= BATTERY_LOW_V ? '' : ' CHARGE')]] : []),
        ...(d.mag >= 0 ? [['Compass (optional)', d.mag === 2, d.mag === 2 ? 'NOSE TO ' + d.heading + '°' : d.mag ? 'TURN ROCKET ALL WAYS' : 'FAULT', true]] : []),
        ...(d.radio >= 0 ? [['Live radio (optional)', d.radio === 1, d.radio === 1 ? 'SENDING' : 'FAULT', true]] : []),
        ['GPS lock (optional)', d.fix && d.sats >= 5, d.sats + ' SATS, HDOP ' + d.hdop.toFixed(1), true]
      ];
      const go = checks.every(c => c[1] || c[3]);
      const badge = document.getElementById('go-badge');
      badge.innerText = d.state !== 0 ? 'IN FLIGHT MODE' : go ? 'GO' : 'NO-GO';
      badge.style.color = d.state !== 0 ? '#a1a1aa' : go ? '#22c55e' : '#ef4444';
      document.getElementById('preflight').innerHTML = checks.map(c =>
        `<div class="chk-item"><span>${c[0]}</span><span class="pill ${c[1] ? 'pill-ok' : 'pill-wait'}">${c[2]}</span></div>`).join('') +
        `<div class="chk-item"><span>Density altitude</span><span>${Math.round(densityAlt)} m</span></div>` +
        `<div class="chk-item"><span>Phone signal (walk to find rocket)</span><span>${d.rssi ? d.rssi + ' dBm' : '--'}</span></div>`;
    }

    function updateReport() {
      fetch('/report', { headers: { 'X-Zero-Token': API_TOKEN } }).then(r => r.json()).then(r => {
        const sec = ms => ms ? (ms / 1000).toFixed(1) : '--';
        const num = (v, n) => v ? v.toFixed(n) : '--';
        const ejectGap = r.eject && r.apogee ? ((r.eject - r.apogee) / 1000).toFixed(1) : null;
        document.getElementById('rpt-title').innerText = (r.live ? 'FLIGHT REPORT' : 'LAST FLIGHT') + (r.log ? ' // LOG ' + r.log : '');
        const warn = [];
        if (r.flags & 2) warn.push('FAST DESCENT');
        if (r.flags & 1) warn.push('ACCEL OVER 16G');
        if (r.resets) warn.push('RESET IN FLIGHT');
        document.getElementById('rpt-warn').innerText = warn.join(', ');
        document.getElementById('report').innerHTML =
          cell('APOGEE', num(r.alt, 1), 'm') + cell('TOP SPEED', num(r.vz, 1), 'm/s') + cell('MACH', num(r.mach, 2)) +
          cell('PEAK LOAD', num(r.g, 1), 'G') + cell('OFF THE ROD', num(r.rod, 1), 'm/s') + cell('MAX Q', num(r.q / 1000, 2), 'kPa') +
          cell('BURN TIME', sec(r.burnout), 's') + cell('TILT AT BURNOUT', num(r.tilt, 0), '°') + cell('MAX SPIN', num(r.spin / 360, 1), 'rev/s') +
          cell('TIME TO APOGEE', sec(r.apogee), 's') + cell('BEST MOTOR DELAY', num(r.delay, 1), 's') +
          cell('EJECTION', ejectGap === null ? '--' : Math.abs(ejectGap).toFixed(1), ejectGap === null ? '' : ejectGap < 0 ? 's early' : 's late') +
          cell('DESCENT', num(r.descent, 1), 'm/s') + cell('WIND DRIFT', num(r.drift, 1), r.drift ? 'm/s to ' + r.driftDeg.toFixed(0) + '°' : '') +
          cell('LANDED', num(r.dist, 0), r.dist ? 'm at ' + r.bearing.toFixed(0) + '°' : '');
      }).catch(() => {});
    }

    function updateTrace() {
      fetch('/trace', { headers: { 'X-Zero-Token': API_TOKEN } }).then(r => r.ok ? r.json() : []).then(pts => {
        const c = document.getElementById('traceCanvas'), ctx = c.getContext('2d');
        ctx.clearRect(0, 0, c.width, c.height);
        ctx.font = '11px monospace';
        ctx.fillStyle = '#71717a';
        if (pts.length < 2) { ctx.fillText('Appears after landing', 170, 120); return; }
        const L = 10, R = c.width - 10, T = 22, B = c.height - 22, tEnd = pts[pts.length - 1][0];
        const line = (i, color) => {
          const hi = Math.max(1, ...pts.map(p => p[i])), lo = Math.min(0, ...pts.map(p => p[i]));
          ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath();
          pts.forEach((p, k) => {
            const x = L + (R - L) * p[0] / tEnd, y = B - (B - T) * (p[i] - lo) / (hi - lo);
            if (k) ctx.lineTo(x, y); else ctx.moveTo(x, y);
          });
          ctx.stroke();
          return hi;
        };
        const topV = line(2, '#f59e0b'), topA = line(1, '#fafafa');
        ctx.fillText(`peak ${topA.toFixed(0)} m, ${topV.toFixed(0)} m/s`, L, 14);
        ctx.fillText(`${(tEnd / 1000).toFixed(0)} s`, R - 30, B + 16);
      }).catch(() => {});
    }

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
          msgEl.innerText = "HOLD STILL 2S";
        } else {
          msgEl.innerText = txt;
        }
        setTimeout(() => { updateHealthBanner(); }, 2500);
      });
    }

    function downloadCSV() {
      const n = prompt('Flight log number (1-99), or 0 for the summary of all flights. This session is recording to log ' + telem.log + '.', telem.log);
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
        a.download = n.trim() === '0' ? 'flights.csv' : 'flight_' + n.padStart(2, '0') + '.csv';
        document.body.appendChild(a);
        a.click();
        a.remove();
        window.URL.revokeObjectURL(url);
      });
    }

    function updateHealthBanner() {
      const msgEl = document.getElementById('sys-msg');
      const missing = [['SD', telem.sdOk], ['BARO', telem.bmeOk], ['IMU', telem.imuOk]].filter(s => !s[1]).map(s => s[0]);
      if (Date.now() - lastRx > 2000) {
        msgEl.style.color = '#ef4444';
        msgEl.innerText = 'LINK LOST';
      } else if (missing.length) {
        msgEl.style.color = '#ef4444';
        msgEl.innerText = 'NOT FOUND: ' + missing.join(', ');
      } else if (telem.sdErr) {
        msgEl.style.color = '#ef4444';
        msgEl.innerText = 'SD WRITE FAULT';
      } else {
        msgEl.style.color = '#22c55e';
        msgEl.innerText = 'NOMINAL';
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

      if (telem.state === 1 && !telem.burn) {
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
        lastRx = Date.now();
        callouts(data);
        updatePreflight(data);
        document.getElementById('map-link').href = `geo:${data.lat},${data.lng}?q=${data.lat},${data.lng}`;
        if (data.state !== reportState) {
          reportState = data.state;
          updateReport();
          updateTrace();
        }
        document.getElementById('alt').innerText = data.alt.toFixed(1);
        document.getElementById('vz').innerText = data.vz.toFixed(1);
        document.getElementById('max-alt').innerText = data.maxAlt.toFixed(1);
        document.getElementById('max-vz').innerText = data.maxVz.toFixed(1);
        document.getElementById('g-now').innerText = data.g.toFixed(2);
        document.getElementById('max-g').innerText = data.maxG.toFixed(2) + 'G';
        document.getElementById('temp').innerText = data.temp.toFixed(1);
        document.getElementById('hum').innerText = data.hum ? Math.round(data.hum) : '--';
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

        let totalTilt = data.tilt;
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
        if (data.state === 1 && data.burn) document.getElementById('phase-txt').innerText = `COASTING TO ${data.pred.toFixed(0)} M`;
        if (data.state === 2 && data.fast) document.getElementById('phase-txt').innerText = 'FAST DESCENT';
        updateChecklist(data.state);

        let prev = pathHistory[pathHistory.length - 1];
        if (Math.hypot(data.px - prev.x, data.py - prev.y, data.alt - prev.z) > 0.05) {
          pathHistory.push({x: data.px, y: data.py, z: data.alt});
          if (pathHistory.length > 400) pathHistory.shift();
        }

        drawAttitudeAxes();
        drawTrajectoryAxes();
      }).catch(updateHealthBanner);
    }, 150);
    setInterval(() => { if (telem.state > 0) updateReport(); }, 2000);
  </script>
</body>
</html>
)rawliteral";

// ============================================================================
// HTTP ENDPOINT HANDLERS
// ============================================================================
bool inFlight() {
  return flightState == STATE_FLIGHT || flightState == STATE_APOGEE;
}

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

  zeroRequested = true;   // Done by sensorTask, which owns the sensors
  server.send(200, "text/plain", "ZEROING");
}

void handleDownload() {
  if (!isAuthenticated()) {
    server.send(403, "text/plain", "FORBIDDEN");
    return;
  }
  if (inFlight()) {
    server.send(409, "text/plain", "LOCKED IN FLIGHT");
    return;
  }
  if (!sdOk) {              // loggerTask may be changing the file name
    server.send(404, "text/plain", "No SD card.");
    return;
  }
  // Optional ?n=1..99 selects an earlier flight, 0 the summary; default is the current log
  String logFile = currentLogFile;
  if (server.hasArg("n")) {
    char fname[24];
    snprintf(fname, sizeof(fname), "/flight_%02d.csv", (int)server.arg("n").toInt());
    logFile = server.arg("n").toInt() == 0 ? SUMMARY_FILE : fname;
  }
  if (!SD.exists(logFile)) {
    server.send(404, "text/plain", "No flight log found on SD card.");
    return;
  }
  File f = SD.open(logFile, FILE_READ);
  if (!f) {
    server.send(500, "text/plain", "Could not open flight log.");
    return;
  }
  // Send in chunks so a long download keeps feeding the watchdog
  size_t left = f.size();   // The log may still be growing, so stop at the size promised here
  server.setContentLength(left);
  server.send(200, "text/csv", "");
  static uint8_t chunk[1024];
  size_t n;
  while (left > 0 && !inFlight() && (n = f.read(chunk, min(left, sizeof(chunk)))) > 0) {
    left -= n;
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

  Telemetry t = latestTelemetry();
  wifi_sta_list_t phones;
  int rssi = (esp_wifi_ap_get_sta_list(&phones) == ESP_OK && phones.num > 0) ? phones.sta[0].rssi : 0;

  char buf[1024];
  snprintf(buf, sizeof(buf),
    "{\"alt\":%.1f,\"vz\":%.1f,\"g\":%.2f,\"ax\":%.1f,\"ay\":%.1f,\"pitch\":%.1f,\"roll\":%.1f,\"yaw\":%.1f,"
    "\"px\":%.1f,\"py\":%.1f,\"lat\":%.6f,\"lng\":%.6f,\"sats\":%d,\"fix\":%s,"
    "\"state\":%u,\"met\":%lu,\"maxAlt\":%.1f,\"maxVz\":%.1f,\"maxG\":%.2f,\"temp\":%.1f,\"hum\":%.0f,\"press\":%.1f,\"sdErr\":%s,"
    "\"sdOk\":%s,\"bmeOk\":%s,\"imuOk\":%s,\"log\":%u,"
    "\"calOk\":%s,\"tilt\":%.1f,\"burn\":%s,\"eject\":%s,\"fast\":%s,\"pred\":%.1f,\"rssi\":%d,\"hdop\":%.1f,"
    "\"density\":%.4f,\"dropped\":%lu,\"imuDrops\":%u,\"baroDrops\":%u,\"sdDrops\":%u,\"batt\":%.2f,\"radio\":%d,\"mag\":%d,\"heading\":%.0f}",
    t.agl, t.vz, t.totalG, t.ax, t.ay, t.pitch, t.roll, t.yaw,
    t.posX, t.posY, t.lat, t.lng, t.sats,
    t.fix ? "true" : "false",
    (unsigned)t.state, (unsigned long)t.met, t.rpt.maxAlt, t.rpt.maxVz, t.rpt.maxG,
    t.tempC, t.humidity, t.pressure, sdError ? "true" : "false",
    sdOk ? "true" : "false", bmeOk ? "true" : "false", imuOk ? "true" : "false", (unsigned)logNumber,
    t.calOk ? "true" : "false", t.tilt, t.burnout ? "true" : "false", t.ejected ? "true" : "false",
    (t.flags & FLAG_FAST_DESCENT) ? "true" : "false", t.predicted, rssi, t.hdop,
    t.density, (unsigned long)droppedRows, (unsigned)imuDrops, (unsigned)baroDrops, (unsigned)sdDrops, t.battV, radioState, magState, t.heading);
  server.send(200, "application/json", buf);
}

// Current flight once launched, otherwise the previous one from flash
void handleReport() {
  if (!isAuthenticated()) {
    server.send(403, "text/plain", "FORBIDDEN");
    return;
  }
  Telemetry t = latestTelemetry();
  bool live = t.state != STATE_STANDBY;
  const FlightReport& r = live ? t.rpt : lastReport;
  char buf[640];
  snprintf(buf, sizeof(buf),
    "{\"live\":%s,\"log\":%u,\"alt\":%.1f,\"vz\":%.1f,\"mach\":%.3f,\"g\":%.2f,\"q\":%.0f,\"rod\":%.1f,\"spin\":%.0f,"
    "\"burnout\":%ld,\"tilt\":%.1f,\"apogee\":%ld,\"delay\":%.1f,\"eject\":%ld,\"land\":%ld,\"descent\":%.1f,"
    "\"drift\":%.1f,\"driftDeg\":%.0f,\"dist\":%.0f,\"bearing\":%.0f,\"flags\":%u,\"resets\":%u}",
    live ? "true" : "false", (unsigned)r.logNum, r.maxAlt, r.maxVz, r.maxMach, r.maxG, r.maxQPa, r.rodExitSpeed, r.maxSpinDps,
    (long)r.burnoutMs, r.burnoutTilt, (long)r.apogeeMs, r.bestDelay, (long)r.ejectMs, (long)r.landMs, r.descentRate,
    r.driftSpeed, r.driftDeg, r.landDist, r.landDeg, (unsigned)r.flags, (unsigned)r.resets);
  server.send(200, "application/json", buf);
}

// Whole flight at up to 10 points a second, so the graph has no gaps from lost Wi-Fi
void handleTrace() {
  if (!isAuthenticated()) {
    server.send(403, "text/plain", "FORBIDDEN");
    return;
  }
  if (flightState != STATE_LANDED) {
    server.send(200, "application/json", "[]");
    return;
  }
  String out;
  out.reserve(traceLen * 32 + 2);
  out = "[";
  for (uint16_t i = 0; i < traceLen; i++) {
    char p[64];
    snprintf(p, sizeof(p), "%s[%lu,%.1f,%.1f,%.1f]", i ? "," : "", (unsigned long)trace[i].ms, trace[i].alt, trace[i].vz, trace[i].g);
    out += p;
  }
  out += "]";
  server.send(200, "application/json", out);
}

// ============================================================================
// MODULAR FLIGHT COMPUTER SUBSYSTEMS
// Everything from here to publishTelemetry() runs only inside sensorTask.
// ============================================================================

// Rotates a sensor reading so +Z points at the nose
Vec3 applyMount(const Vec3& v) {
  switch (MOUNT_UP_AXIS * 2 + (MOUNT_UP_NEGATIVE ? 1 : 0)) {
    case 0:  return {v.y, v.z, v.x};    // +X up
    case 1:  return {v.z, v.y, -v.x};   // -X up
    case 2:  return {v.z, v.x, v.y};    // +Y up
    case 3:  return {v.x, v.z, -v.y};   // -Y up
    case 5:  return {v.x, -v.y, -v.z};  // -Z up
    default: return v;                          // +Z up
  }
}

// ============================================================================
// I2C AND THE SENSOR CHIPS
// ============================================================================

uint8_t i2cError = 0;   // Last Wire error: 2 = no answer, 5 = timeout, 9 = answered but sent no data

// On the real board the first transfer after a pause on the bus usually fails, even a 10 ms one.
// So every read here is retried, and slower library reads are made straight after one of these.
bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
  for (uint8_t tries = 0; tries < 3; tries++) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    i2cError = Wire.endTransmission();
    if (i2cError != 0) continue;
    if (Wire.requestFrom(addr, n) == n) {
      for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
      return true;
    }
    i2cError = 9;
  }
  return false;
}

int readReg(uint8_t addr, uint8_t reg) {
  uint8_t v;
  return readRegs(addr, reg, &v, 1) ? v : -1;
}

bool regIs(uint8_t addr, uint8_t reg, uint8_t want) {
  for (uint8_t tries = 0; tries < 3; tries++) {
    if (readReg(addr, reg) == want) return true;
  }
  return false;
}

struct RegSetting { uint8_t reg, value; };

#if CUSTOM_PCB
const char* IMU_NAME  = "LSM6DSV";
const char* BARO_NAME = "HP203B";
constexpr uint8_t IMU_ADDRS[]  = {0x6A, 0x6B};
constexpr uint8_t BARO_ADDRS[] = {0x76, 0x77};
constexpr uint8_t IMU_ID_REG = 0x0F, IMU_ID = 0x70;
constexpr RegSetting IMU_SETTINGS[] = {
  {0x12, 0x44},   // Each reading is kept whole while it is read
  {0x15, 0x04},   // 2000 deg/s
  {0x17, 0x23},   // 16 g, filter at a tenth of its rate: 48 Hz
  {0x18, 0x08},   // That filter on
  {0x10, 0x08},   // Accelerometer running at 480 Hz
  {0x11, 0x07},   // Gyro running at 240 Hz
};
constexpr RegSetting IMU_HEALTH = {0x17, 0x23};
#else
const char* IMU_NAME  = "MPU-6500";
const char* BARO_NAME = "BME280";
constexpr uint8_t IMU_ADDRS[]  = {0x68, 0x69};
constexpr uint8_t BARO_ADDRS[] = {0x76, 0x77};
constexpr uint8_t IMU_ID_REG = 0x75, IMU_ID = 0x70;
constexpr RegSetting IMU_SETTINGS[] = {
  {0x6B, 0x01},   // Awake, best clock
  {0x6C, 0x00},   // All axes on
  {0x6A, 0x00},   // FIFO and I2C master off
  {0x19, 0x00},   // No sample divider
  {0x1A, 0x03},   // Gyro filter ~41 Hz, matched to the 100 Hz loop
  {0x1B, 0x18},   // 2000 deg/s
  {0x1D, 0x03},   // Accelerometer filter ~41 Hz
  {0x1C, 0x18},   // 16 g
};
constexpr RegSetting IMU_HEALTH = {0x1C, 0x18};
#endif

// This register goes back to its default if the chip loses power even for an instant,
// so the right value proves the chip is connected and still set up.
bool imuHealthy() { return regIs(imuAddr, IMU_HEALTH.reg, IMU_HEALTH.value); }

// Sets the chip up without resetting it, and reads every setting back
bool configureImu() {
  for (auto& s : IMU_SETTINGS) {
    bool ok = false;
    uint8_t writeError = 0;
    for (uint8_t tries = 0; tries < 5 && !ok; tries++) {
      Wire.beginTransmission(imuAddr);
      Wire.write(s.reg);
      Wire.write(s.value);
      writeError = Wire.endTransmission();
      ok = regIs(imuAddr, s.reg, s.value);
    }
    if (!ok) {
      int got = readReg(imuAddr, s.reg);
      Serial.printf("[FAIL] %s: setting 0x%02X should be 0x%02X, reads 0x%02X (write error %u, read error %u), chip ID reads 0x%02X\n",
                    IMU_NAME, s.reg, s.value, got & 0xFF, writeError, i2cError, readReg(imuAddr, IMU_ID_REG) & 0xFF);
      return false;
    }
  }
  return true;
}

#if CUSTOM_PCB
// Acceleration in g and rotation in deg/s, before offsets
bool readImu(Vec3& acc, Vec3& gyr) {
  uint8_t b[12];
  if (!regIs(imuAddr, IMU_ID_REG, IMU_ID) || !readRegs(imuAddr, 0x22, b, sizeof(b))) return false;
  auto counts = [&b](uint8_t i) { return (float)(int16_t)(b[i + 1] << 8 | b[i]); };
  constexpr float DPS = 0.070f, G = 0.000488f;   // Per count, from the data sheet
  gyr = {counts(0) * DPS, counts(2) * DPS, counts(4) * DPS};
  acc = {counts(6) * G, counts(8) * G, counts(10) * G};
  return true;
}

// The HP203B makes one reading per command, so each call collects the last one and orders the next
constexpr uint8_t HP_CONVERT = 0x48;   // Pressure and temperature, 1024 samples, 32.8 ms
constexpr uint8_t HP_READ    = 0x10;
constexpr uint8_t HP_STATUS  = 0x8D;   // Bit 6 = finished
uint8_t baroFails = 0;

bool baroHealthy() { return baroFails < 4; }

bool orderBaroReading() {
  for (uint8_t tries = 0; tries < 3; tries++) {
    Wire.beginTransmission(bmeAddr);
    Wire.write(HP_CONVERT);
    i2cError = Wire.endTransmission();
    if (i2cError == 0) return true;
  }
  return false;
}

// Pressure in hPa, or 0 if there is no believable reading. Also sets tempC.
float readBaroHpa() {
  uint8_t b[6];
  float hpa = 0.0f;
  int status = readReg(bmeAddr, HP_STATUS);
  for (uint8_t i = 0; i < 20 && status >= 0 && !(status & 0x40); i++) {   // Called early: let it finish
    delay(2);
    status = readReg(bmeAddr, HP_STATUS);
  }
  if (status >= 0 && readRegs(bmeAddr, HP_READ, b, sizeof(b))) {
    int32_t t = (b[0] & 0x0F) << 16 | b[1] << 8 | b[2];      // 20 bits, signed
    if (t & 0x80000) t -= 0x100000;
    hpa = ((b[3] & 0x0F) << 16 | b[4] << 8 | b[5]) / 100.0f;
    if (hpa > 300.0f && hpa < 1200.0f) tempC = t / 100.0f;
    else hpa = 0.0f;
  }
  orderBaroReading();
  if (hpa > 0.0f) baroFails = 0;
  else if (baroFails < 255) baroFails++;
  return hpa;
}

void readClimate() {}                // Temperature comes with the pressure, and there is no humidity sensor
#else
Adafruit_BME280 bme;

// Acceleration in g and rotation in deg/s, before offsets
bool readImu(Vec3& acc, Vec3& gyr) {
  uint8_t b[14];
  if (!regIs(imuAddr, IMU_ID_REG, IMU_ID) || !readRegs(imuAddr, 0x3B, b, sizeof(b))) return false;
  auto counts = [&b](uint8_t i) { return (float)(int16_t)(b[i] << 8 | b[i + 1]); };
  constexpr float PER_G = 2048.0f, PER_DPS = 16.4f;      // 16 g and 2000 deg/s ranges
  acc = {counts(0) / PER_G, counts(2) / PER_G, counts(4) / PER_G};
  gyr = {counts(8) / PER_DPS, counts(10) / PER_DPS, counts(12) / PER_DPS};
  return true;
}

bool baroHealthy() { return regIs(bmeAddr, 0xF4, 0x57); }   // x2 temp, x16 pressure, running

// Pressure in hPa, or 0 if there is no believable reading (the BME280 covers 300 to 1100)
float readBaroHpa() {
  for (uint8_t tries = 0; tries < 3; tries++) {
    baroHealthy();                   // Wakes the bus, see readRegs()
    float hpa = bme.readPressure() / 100.0f;
    if (hpa > 300.0f && hpa < 1100.0f) return hpa;
  }
  return 0.0f;
}

void readClimate() {
  tempC = bme.readTemperature();
  humidityPct = bme.readHumidity();
}
#endif

void calibrateImu() {
  constexpr uint16_t SAMPLES = 400;
  float v[3] = {0, 0, 0}, w[3] = {0, 0, 0};
  uint16_t good = 0;
  for (uint16_t i = 0; i < SAMPLES; i++) {
    Vec3 a, g;
    if (readImu(a, g)) {
      v[0] += a.x; v[1] += a.y; v[2] += a.z;
      w[0] += g.x; w[1] += g.y; w[2] += g.z;
      good++;
    }
    delay(2);
  }
  for (uint8_t i = 0; i < 3; i++) {
    v[i] /= max(good, (uint16_t)1);
    w[i] /= max(good, (uint16_t)1);
  }
  // Take 1 g off whichever axis carries gravity
  uint8_t gAxis = 0;
  for (uint8_t i = 1; i < 3; i++) {
    if (fabsf(v[i]) > fabsf(v[gAxis])) gAxis = i;
  }
  v[gAxis] -= v[gAxis] < 0.0f ? -1.0f : 1.0f;
  accOffset = {v[0], v[1], v[2]};
  gyrOffset = {w[0], w[1], w[2]};

  float maxOffsetG  = fmaxf(fabsf(v[0]), fmaxf(fabsf(v[1]), fabsf(v[2])));
  float maxGyroBias = fmaxf(fabsf(w[0]), fmaxf(fabsf(w[1]), fabsf(w[2])));
  calOk = good > SAMPLES * 3 / 4 && maxOffsetG < CAL_MAX_OFFSET_G && maxGyroBias < CAL_MAX_GYRO_DPS && imuHealthy();
  imuCalibrated = calOk;
}

void readSensors(float dt);
void levelAttitude();
void zeroSensors();

// ============================================================================
// FINDING THE SENSORS
// Used by setup() first, then only by sensorTask.
// ============================================================================

// A powered sensor board holds this wire HIGH against the ESP32's weak pull-down
bool wireIsHigh(uint8_t pin) {
  pinMode(pin, INPUT_PULLDOWN);
  delay(2);
  return digitalRead(pin);
}

// Restarts the bus. A sensor cut off in the middle of a reading can hold SDA low
// until it is clocked through the rest of its byte. Returns false if a wire is stuck low.
bool restartI2c() {
  Wire.end();
  pinMode(I2C_SDA_PIN, OUTPUT_OPEN_DRAIN);
  pinMode(I2C_SCL_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(I2C_SDA_PIN, HIGH);
  for (uint8_t i = 0; i < 9; i++) {
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
  }
  digitalWrite(I2C_SCL_PIN, LOW);    // Finish with a STOP
  digitalWrite(I2C_SDA_PIN, LOW);
  delayMicroseconds(5);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(5);
  digitalWrite(I2C_SDA_PIN, HIGH);

  bool sdaHigh = wireIsHigh(I2C_SDA_PIN);
  bool sclHigh = wireIsHigh(I2C_SCL_PIN);
  if (!sdaHigh) Serial.printf("[I2C] SDA (GPIO %u) is stuck LOW: sensors have no power, wire is off, or shorted to GND\n", I2C_SDA_PIN);
  if (!sclHigh) Serial.printf("[I2C] SCL (GPIO %u) is stuck LOW: sensors have no power, wire is off, or shorted to GND\n", I2C_SCL_PIN);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_HZ);
  Wire.setTimeOut(20);
  Wire.beginTransmission(0x08);      // The first probe after a restart can give a false hit
  Wire.endTransmission();
  return sdaHigh && sclHigh;
}

void printScan() {
  char line[96] = "[SCAN] Found:";
  size_t len = strlen(line);
  uint8_t timeouts = 0;
  for (uint8_t addr = 0x08; addr < (CUSTOM_PCB ? 0x7D : 0x78) && timeouts < 3; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 5) timeouts++;
    if (err == 0 && len < sizeof(line) - 8) len += snprintf(line + len, sizeof(line) - len, " 0x%02X", addr);
  }
  if (timeouts >= 3)                        Serial.println("[SCAN] Stopped, the bus is not responding");
  else if (len == strlen("[SCAN] Found:"))  Serial.println("[SCAN] Nothing found");
  else                                      Serial.println(line);
}

// Looks for a chip at two addresses. Returns the ID it gives, or -1 if neither answers.
int findChip(const uint8_t (&addrs)[2], uint8_t idReg, uint8_t want, uint8_t& found) {
  for (uint8_t addr : addrs) {
    int id = regIs(addr, idReg, want) ? want : readReg(addr, idReg);
    if (id < 0) continue;
    found = addr;
    return id;
  }
  return -1;
}

bool startImu() {
  int id = findChip(IMU_ADDRS, IMU_ID_REG, IMU_ID, imuAddr);
  if (id < 0) {
    Serial.printf("[FAIL] %s: no answer at 0x%02X or 0x%02X (I2C error %u)\n", IMU_NAME, IMU_ADDRS[0], IMU_ADDRS[1], i2cError);
    return false;
  }
  if (id != IMU_ID) {
    Serial.printf("[FAIL] %s: 0x%02X answers with chip ID 0x%02X instead of 0x%02X\n", IMU_NAME, imuAddr, id, IMU_ID);
    return false;
  }
  if (!configureImu()) return false;
  delay(50);                         // Let the filters fill at the new settings
  Serial.printf("[OK] %s motion sensor at 0x%02X\n", IMU_NAME, imuAddr);
  return true;
}

#if CUSTOM_PCB
bool startBaro() {
  for (uint8_t addr : BARO_ADDRS) {
    bmeAddr = addr;                  // The HP203B has no chip ID, so a believable reading is the proof
    if (!orderBaroReading()) continue;
    if (readBaroHpa() > 0.0f) {
      Serial.printf("[OK] %s barometer at 0x%02X\n", BARO_NAME, bmeAddr);
      return true;
    }
    Serial.printf("[FAIL] %s: 0x%02X answers, but gives no believable pressure (status 0x%02X)\n",
                  BARO_NAME, addr, readReg(addr, HP_STATUS) & 0xFF);
    return false;
  }
  Serial.printf("[FAIL] %s: no answer at 0x%02X or 0x%02X\n", BARO_NAME, BARO_ADDRS[0], BARO_ADDRS[1]);
  return false;
}
#else
bool startBaro() {
  int id = findChip(BARO_ADDRS, 0xD0, 0x60, bmeAddr);
  if (id < 0) {
    Serial.println("[FAIL] BME280: no answer at 0x76 or 0x77");
    return false;
  }
  if (id != 0x60) {
    Serial.printf("[FAIL] BME280: 0x%02X answers with chip ID 0x%02X instead of 0x60%s\n", bmeAddr, id,
                  id == 0x58 ? " (this is a BMP280)" : "");
    return false;
  }
  bool started = bme.begin(bmeAddr, &Wire);
  baroHealthy();                     // begin() ends with a pause, see readRegs()
  // FILTER_OFF gives raw unfiltered barometric altitude for drift analysis
  bme.setSampling(Adafruit_BME280::MODE_NORMAL,
                  Adafruit_BME280::SAMPLING_X2,
                  Adafruit_BME280::SAMPLING_X16,
                  Adafruit_BME280::SAMPLING_X1,
                  Adafruit_BME280::FILTER_OFF,
                  Adafruit_BME280::STANDBY_MS_0_5);
  if (!started || !baroHealthy()) {
    Serial.printf("[FAIL] BME280: found at 0x%02X but setup failed (library %s, setting 0xF4 reads 0x%02X, I2C error %u)\n",
                  bmeAddr, started ? "OK" : "failed", readReg(bmeAddr, 0xF4) & 0xFF, i2cError);
    return false;
  }
  delay(60);                         // One full reading at the new settings
  Serial.printf("[OK] BME280 barometer at 0x%02X\n", bmeAddr);
  return true;
}
#endif

#if CUSTOM_PCB
constexpr uint8_t MAG_ADDR = 0x7C;   // QMC6309

// Returns the new magState
int8_t startMag() {
  if (!regIs(MAG_ADDR, 0x00, 0x90)) {
    Serial.printf("[FAIL] QMC6309 compass: no answer at 0x%02X\n", MAG_ADDR);
    return 0;
  }
  for (RegSetting set : {RegSetting{0x0B, 0x28}, RegSetting{0x0A, 0x61}}) {   // 50 Hz, 8 gauss; then filters on, running
    Wire.beginTransmission(MAG_ADDR);
    Wire.write(set.reg);
    Wire.write(set.value);
    Wire.endTransmission();
    if (!regIs(MAG_ADDR, set.reg, set.value)) {
      Serial.printf("[FAIL] QMC6309 compass: setting 0x%02X did not stick\n", set.reg);
      return 0;
    }
  }
  bool known = prefs.getBytesLength("mag") == sizeof(magOffset);
  if (known) prefs.getBytes("mag", &magOffset, sizeof(magOffset));
  Serial.printf("[OK] QMC6309 compass at 0x%02X%s\n", MAG_ADDR, known ? "" : ", turn the rocket in every direction to calibrate it");
  return known ? 2 : 1;
}
#endif

// Scan, then start whatever is missing at the address where it was found
void connectSensors() {
  if (restartI2c()) printScan();
  if (!imuOk) imuOk = startImu();
  if (!bmeOk) bmeOk = startBaro();
#if CUSTOM_PCB
  if (magState == 0) magState = startMag();
#endif
}

// Run 20 times a second. A sensor that stops answering is reported, counted and restarted.
void checkSensors() {
  static uint32_t lastTryMs = 0;
  static uint32_t imuGoodMs = 0, baroGoodMs = 0;
  bool onPad = flightState == STATE_STANDBY;
  // In flight, a short glitch is not worth losing the attitude for
  uint32_t allowedMs = onPad ? 0 : FLIGHT_LOSS_MS;
  uint32_t nowMs = millis();
  bool imuMissed  = imuOk && !imuHealthy();
  bool baroMissed = bmeOk && !baroHealthy();
  if (!imuMissed)  imuGoodMs  = nowMs;
  if (!baroMissed) baroGoodMs = nowMs;
  if (imuMissed && nowMs - imuGoodMs >= allowedMs) {
    imuOk = false;
    attitudeValid = false;
    imuDrops = imuDrops + 1;
    lastTryMs = 0;
    Serial.printf("[LOST] %s dropped out at %.1f s (%u times). Check its wires.\n", IMU_NAME, millis() / 1000.0f, (unsigned)imuDrops);
  }
  if (baroMissed && nowMs - baroGoodMs >= allowedMs) {
    bmeOk = false;
    baroDrops = baroDrops + 1;
    lastTryMs = 0;
    Serial.printf("[LOST] %s dropped out at %.1f s (%u times). Check its wires.\n", BARO_NAME, millis() / 1000.0f, (unsigned)baroDrops);
  }
  if (imuOk && bmeOk) return;
  if (onPad && launchSampleCnt > 0) return;   // May be the start of a launch; decide on the next check

  if (lastTryMs != 0 && millis() - lastTryMs < (onPad ? SENSOR_RETRY_MS : 1000)) return;
  bool hadImu = imuOk;
  if (onPad) {
    connectSensors();
  } else {                           // In flight, skip the scan: every millisecond of data counts
    restartI2c();
    if (!imuOk) imuOk = startImu();
    if (!bmeOk) bmeOk = startBaro();
  }
  lastTryMs = millis();

  if (!onPad) return;
  if ((imuOk && !imuCalibrated) || (bmeOk && !baroZeroed)) {
    Serial.println("[CAL] Keep it still...");   // First time seen: calibrate before it can show GO
    delay(500);
    zeroSensors();
  } else if (imuOk && !hadImu) {
    delay(50);                       // Let the filter fill before levelling
    readSensors(0.0f);
    levelAttitude();
    attitudeValid = true;
  }
}

void readSensors(float dt) {
  static uint8_t baroTick = 0;
  static float   baroDt   = 0.0f;
  baroNew = false;
  baroDt += dt;
  float hpa = 0.0f;
  if (bmeOk && ++baroTick >= BARO_EVERY_N) {
    baroTick = 0;
    hpa = readBaroHpa();
  }
  if (hpa > 0.0f) {
    prevPosZ = posZ;
    currentPressureHpa = hpa;
    posZ = 44330.0f * (1.0f - powf(currentPressureHpa / groundPressureHpa, 0.1903f));
    velZ = (posZ - prevPosZ) / baroDt;
    readClimate();
    baroDt = 0.0f;
    baroNew = true;
  }

  Vec3 accel, gyr;
  imuReadOk = imuOk && readImu(accel, gyr);
  if (imuReadOk) {
    accel = applyMount({accel.x - accOffset.x, accel.y - accOffset.y, accel.z - accOffset.z});
    gyr   = applyMount({gyr.x - gyrOffset.x, gyr.y - gyrOffset.y, gyr.z - gyrOffset.z});

    bodyAx = accel.x * GRAVITY_MS2;
    bodyAy = accel.y * GRAVITY_MS2;
    bodyAz = accel.z * GRAVITY_MS2;
    gyroX = gyr.x; gyroY = gyr.y; gyroZ = gyr.z;
    totalG = sqrtf(accel.x * accel.x + accel.y * accel.y + accel.z * accel.z);
  }
}

#if CUSTOM_PCB
// At rest, turns the attitude so its Y axis points to true north. The gyro carries it on in flight.
void updateCompass() {
  constexpr float PER_GAUSS = 4000.0f;
  static Vec3 lo, hi;
  static bool started = false;
  uint8_t b[6];
  if (magState < 1 || !readRegs(MAG_ADDR, 0x01, b, sizeof(b))) return;
  auto gauss = [&b](uint8_t i) { return (int16_t)(b[i + 1] << 8 | b[i]) / PER_GAUSS; };
  Vec3 m = {gauss(0), gauss(2), gauss(4)};

  // Turned in every direction, each axis swings by twice the Earth's field (about 1 gauss).
  // The middle of each swing is the steady field of the battery, rods and other parts.
  if (flightState == STATE_STANDBY) {
    if (!started) lo = hi = m;
    started = true;
    lo = {fminf(lo.x, m.x), fminf(lo.y, m.y), fminf(lo.z, m.z)};
    hi = {fmaxf(hi.x, m.x), fmaxf(hi.y, m.y), fmaxf(hi.z, m.z)};
    float least = fminf(hi.x - lo.x, fminf(hi.y - lo.y, hi.z - lo.z));
    float most  = fmaxf(hi.x - lo.x, fmaxf(hi.y - lo.y, hi.z - lo.z));
    if (most > 1.5f) started = false;        // A magnet came close: start over
    else if (least > 0.7f) {
      Vec3 mid = {(lo.x + hi.x) / 2, (lo.y + hi.y) / 2, (lo.z + hi.z) / 2};
      if (magState == 1) Serial.println("[CAL] Compass calibrated");
      if (fabsf(mid.x - magOffset.x) + fabsf(mid.y - magOffset.y) + fabsf(mid.z - magOffset.z) > 0.02f || magState == 1) {
        magOffset = mid;
        magSave = true;
      }
      magState = 2;
    }
  }

  bool grounded = flightState == STATE_STANDBY || flightState == STATE_LANDED;
  if (magState != 2 || !imuOk || !grounded || fabsf(totalG - 1.0f) > 0.1f) return;
  Vec3 v = applyMount({m.x - magOffset.x, m.y - magOffset.y, m.z - magOffset.z});
  float east  = (1.0f - 2.0f * (qy * qy + qz * qz)) * v.x + 2.0f * (qx * qy - qw * qz) * v.y + 2.0f * (qx * qz + qw * qy) * v.z;
  float north = 2.0f * (qx * qy + qw * qz) * v.x + (1.0f - 2.0f * (qx * qx + qz * qz)) * v.y + 2.0f * (qy * qz - qw * qx) * v.z;
  float turn = atan2f(east, north) * RAD_TO_DEG - MAG_DECLINATION_DEG;   // How far the attitude is off, clockwise
  if (turn > 180.0f) turn -= 360.0f;
  if (turn < -180.0f) turn += 360.0f;
  float h = (fabsf(turn) > 10.0f ? turn : turn * 0.05f) * 0.5f * DEG_TO_RAD;
  float c = cosf(h), d = sinf(h);
  float w = c * qw - d * qz, x = c * qx - d * qy, y = c * qy + d * qx, z = c * qz + d * qw;
  qw = w; qx = x; qy = y; qz = z;
}
#endif

// True compass direction the nose leans towards, or -1 if it is not known
float noseHeading() {
  if (magState != 2 || !imuOk || !(attitudeValid || flightState == STATE_LANDED)) return -1.0f;
  float deg = atan2f(qx * qz + qw * qy, qy * qz - qw * qx) * RAD_TO_DEG;
  return deg < 0.0f ? deg + 360.0f : deg;
}

// Sets attitude from gravity alone (rocket must be at rest)
void levelAttitude() {
  float r = atan2f(bodyAy, bodyAz) * 0.5f;
  float p = atan2f(-bodyAx, sqrtf(bodyAy * bodyAy + bodyAz * bodyAz)) * 0.5f;
  qw = cosf(p) * cosf(r);
  qx = cosf(p) * sinf(r);
  qy = sinf(p) * cosf(r);
  qz = -sinf(p) * sinf(r);
}

// The accelerometer only shows "down" at rest, so in flight the gyro works alone
void updateAttitude(float dt) {
  if (!imuOk) return;
  float upX = 2.0f * (qx * qz - qw * qy);
  float upY = 2.0f * (qy * qz + qw * qx);
  float upZ = 1.0f - 2.0f * (qx * qx + qy * qy);

  float wx = gyroX * DEG_TO_RAD, wy = gyroY * DEG_TO_RAD, wz = gyroZ * DEG_TO_RAD;
  bool grounded = flightState == STATE_STANDBY || flightState == STATE_LANDED;
  if (grounded && fabsf(totalG - 1.0f) < 0.1f) {
    float inv = ATTITUDE_LEVEL_GAIN / (totalG * GRAVITY_MS2);
    wx += (bodyAy * upZ - bodyAz * upY) * inv;
    wy += (bodyAz * upX - bodyAx * upZ) * inv;
    wz += (bodyAx * upY - bodyAy * upX) * inv;
  }

  float h = 0.5f * dt;
  float w = qw - h * (qx * wx + qy * wy + qz * wz);
  float x = qx + h * (qw * wx + qy * wz - qz * wy);
  float y = qy + h * (qw * wy - qx * wz + qz * wx);
  float z = qz + h * (qw * wz + qx * wy - qy * wx);
  float n = 1.0f / sqrtf(w * w + x * x + y * y + z * z);
  qw = w * n; qx = x * n; qy = y * n; qz = z * n;

  upX = 2.0f * (qx * qz - qw * qy);
  upY = 2.0f * (qy * qz + qw * qx);
  upZ = 1.0f - 2.0f * (qx * qx + qy * qy);
  roll    = atan2f(upY, upZ) * RAD_TO_DEG;
  pitch   = atan2f(-upX, sqrtf(upY * upY + upZ * upZ)) * RAD_TO_DEG;
  yaw     = atan2f(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz)) * RAD_TO_DEG;
  tiltDeg = acosf(constrain(upZ, -1.0f, 1.0f)) * RAD_TO_DEG;

  // Strip gravity from the horizontal body axes (raw, no deadband)
  rawLinAx = bodyAx - GRAVITY_MS2 * upX;
  rawLinAy = bodyAy - GRAVITY_MS2 * upY;
  netVerticalAccel = bodyAx * upX + bodyAy * upY + bodyAz * upZ - GRAVITY_MS2;
}

void resetAltitudeFilter() {
  kfH = posZ;
  kfV = 0.0f;
  kfP00 = 1.0f; kfP01 = 0.0f; kfP11 = 1.0f;
  padAlt = posZ;
  aglM = 0.0f;
}

// Two-state Kalman filter: accelerometer drives it at 100 Hz, barometer corrects it at 20 Hz
void updateAltitudeFilter(float dt) {
  // Once the rocket is tumbling or under a parachute its attitude is unknown: barometer only
  bool useImu = imuOk && attitudeValid;
  float a     = useImu ? netVerticalAccel : 0.0f;
  float sigma = useImu ? 2.0f : (flightState != STATE_FLIGHT ? 5.0f : (imuOk ? 15.0f : 30.0f));

  if (!bmeOk) {
    if (flightState == STATE_STANDBY && launchSampleCnt == 0) a = kfV = 0.0f;   // nothing corrects drift on the pad
    if (flightState == STATE_FLIGHT && !useImu) a = -GRAVITY_MS2;               // assume a free coast to apogee
  }

  kfH += kfV * dt + 0.5f * a * dt * dt;
  kfV += a * dt;
  float q = sigma * sigma * dt * dt;
  kfP00 += dt * (2.0f * kfP01 + dt * kfP11) + 0.25f * q * dt * dt;
  kfP01 += dt * kfP11 + 0.5f * q * dt;
  kfP11 += q;

  if (baroNew) {
    static uint8_t rejected = 0;
    float innov = posZ - kfH;
    // An ejection charge briefly pressurises the bay; ignore up to 0.5 s of impossible readings
    if (fabsf(innov) > BARO_GATE_M && rejected < 10) {
      rejected++;
    } else {
      rejected = 0;
      float s  = kfP00 + BARO_NOISE_M * BARO_NOISE_M;
      float k0 = kfP00 / s, k1 = kfP01 / s;
      kfH += k0 * innov;
      kfV += k1 * innov;
      kfP11 -= k1 * kfP01;
      kfP01 -= k0 * kfP01;
      kfP00 -= k0 * kfP00;
    }
  }

  // Follow slow pressure drift on the pad so altitude is measured from the launch moment
  if (flightState == STATE_STANDBY && launchSampleCnt == 0) {
    padAlt += (kfH - padAlt) * dt / PAD_TRACK_SEC;
  }
  aglM = kfH - padAlt;
}

float airDensity() {
  float vapourPa = humidityPct * 6.112f * expf(17.62f * tempC / (243.12f + tempC));   // RH% * hPa = Pa
  float kelvin = tempC + 273.15f;
  return (currentPressureHpa * 100.0f - vapourPa) / (287.05f * kelvin) + vapourPa / (461.495f * kelvin);
}

void updateLaunchDetection(float dt) {
  if (flightState != STATE_STANDBY) return;

  bool verticalSpike = imuOk && (netVerticalAccel > LAUNCH_ACCEL_THRESH_MS2);
  bool baroClimb     = bmeOk && (aglM > LAUNCH_ALT_BACKUP_M) && (kfV > LAUNCH_VZ_BACKUP_MS);

  if (!verticalSpike && !baroClimb) {
    launchSampleCnt = 0;
    return;
  }
  if (launchSampleCnt == 0) {
    launchMs = millis();
    memset(&rpt, 0, sizeof(rpt));
    rpt.maxG = 1.0f;
    rodV = rodH = 0.0f;
  }
  if (totalG > rpt.maxG) rpt.maxG = totalG;

  if (++launchSampleCnt >= LAUNCH_CONFIRM_SAMPLES) {
    flightState = STATE_FLIGHT;
    rpt.logNum = logNumber;
    padTempC = tempC;
    padDensity = airDensity();
    burnoutCnt = apogeeCnt = 0;
    stillStartMs = altStillStartMs = chuteRefMs = 0;
    slowG = totalG;
    predictedApogee = 0.0f;
    apogeeHadFix = false;
    traceLen = 0;
    traceEvery = 10;
    if (gpsFix) {
      originLat = lastValidLat;
      originLng = lastValidLng;
      hasOrigin = true;
    }
    Serial.println(">> [EVENT] LIFTOFF CONFIRMED");
  }
}

// Speed when the rocket has travelled one rod length, from the accelerometer alone
void updateRodExit(float dt) {
  bool rising = launchSampleCnt > 0 && (flightState == STATE_STANDBY || flightState == STATE_FLIGHT);
  if (!imuOk || !rising || rpt.rodExitSpeed > 0.0f) return;
  rodV += netVerticalAccel * dt;
  rodH += rodV * dt;
  if (rodH >= LAUNCH_ROD_M) rpt.rodExitSpeed = rodV;
}

void updateDeadReckoning(float dt) {
  if (!imuOk || flightState == STATE_LANDED) return;

  if (attitudeValid) {
    // Rotate linear acceleration into the level frame via heading
    float yawRad = yaw * DEG_TO_RAD;
    velX += (rawLinAx * cosf(yawRad) - rawLinAy * sinf(yawRad)) * dt;
    velY += (rawLinAx * sinf(yawRad) + rawLinAy * cosf(yawRad)) * dt;
  } else if (gpsFix) {
    velX = gps.speed.mps() * sinf(gps.course.deg() * DEG_TO_RAD);
    velY = gps.speed.mps() * cosf(gps.course.deg() * DEG_TO_RAD);
  }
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
  } else {
    currentSats = 0;
  }
}

// Coasting, the accelerometer reads pure drag, which is all that is needed to predict apogee
void predictApogee() {
  float v = fmaxf(kfV, 0.0f);
  float x = fmaxf(-bodyAz / GRAVITY_MS2, 0.0001f);   // drag as a fraction of weight
  predictedApogee   = aglM + v * v / (2.0f * GRAVITY_MS2) * logf(1.0f + x) / x;
  predictedCoastSec = v / GRAVITY_MS2 * atanf(sqrtf(x)) / sqrtf(x);
}

void detectEjection(int32_t met) {
  slowG += (totalG - slowG) * 0.1f;
  if (!imuOk || rpt.ejectMs != 0) return;
  bool coasting = rpt.burnoutMs != 0 || flightState == STATE_APOGEE;
  // The height limit stops a hard landing being mistaken for the ejection charge
  if (coasting && aglM > 0.2f * rpt.maxAlt && totalG - slowG > EJECT_JUMP_G) {
    rpt.ejectMs = met;
    if (flightState == STATE_FLIGHT) {   // Early: work out when it would have peaked without the parachute
      rpt.bestDelay = (met - rpt.burnoutMs) / 1000.0f + predictedCoastSec;
    }
    attitudeValid = false;
    chuteRefMs = 0;
    Serial.printf(">> [EVENT] EJECTION AT T+%.2f s\n", met / 1000.0f);
  }
}

void recordTrace() {
  static uint8_t tick = 0;
  if (++tick < traceEvery) return;
  tick = 0;
  if (traceLen == TRACE_MAX) {      // Full: keep every second point and halve the rate
    for (uint16_t i = 0; i < TRACE_MAX / 2; i++) trace[i] = trace[i * 2];
    traceLen = TRACE_MAX / 2;
    traceEvery *= 2;
  }
  trace[traceLen++] = {(uint32_t)(millis() - launchMs), aglM, kfV, totalG};
}

void updateFlightState() {
  if (flightState != STATE_FLIGHT && flightState != STATE_APOGEE) return;

  uint32_t nowMs = millis();
  int32_t met = nowMs - launchMs;
  if (aglM > rpt.maxAlt) rpt.maxAlt = aglM;
  if (imuOk && fmaxf(fabsf(bodyAx), fmaxf(fabsf(bodyAy), fabsf(bodyAz))) > ACCEL_CLIP_G * GRAVITY_MS2) {
    rpt.flags |= FLAG_ACCEL_CLIPPED;
  }
  detectEjection(met);
  recordTrace();

  if (flightState == STATE_FLIGHT) {
    if (totalG > rpt.maxG)           rpt.maxG = totalG;
    if (rpt.ejectMs == 0 && fabsf(gyroZ) > rpt.maxSpinDps) rpt.maxSpinDps = fabsf(gyroZ);
    if (kfV > rpt.maxVz) {
      rpt.maxVz   = kfV;
      rpt.maxMach = kfV / (331.3f * sqrtf(1.0f + padTempC / 273.15f));
      rpt.maxQPa  = 0.5f * padDensity * kfV * kfV;
    }

    // Thrust pushes the sensor up the rocket; once drag takes over the reading turns negative
    if (imuOk && rpt.burnoutMs == 0) {
      burnoutCnt = (bodyAz < 0.0f) ? burnoutCnt + 1 : 0;
      if (burnoutCnt >= BURNOUT_CONFIRM_SAMPLES) {
        rpt.burnoutMs   = met - BURNOUT_CONFIRM_SAMPLES * 10;
        rpt.burnoutAlt  = aglM;
        rpt.burnoutTilt = tiltDeg;
        Serial.printf(">> [EVENT] BURNOUT AT T+%.2f s\n", rpt.burnoutMs / 1000.0f);
      }
    }
    if (rpt.burnoutMs != 0 && rpt.ejectMs == 0) predictApogee();

    apogeeCnt = (kfV < 0.0f) ? apogeeCnt + 1 : 0;
    if (rpt.maxAlt > APOGEE_MIN_ALT_M && apogeeCnt >= APOGEE_CONFIRM_SAMPLES) {
      flightState = STATE_APOGEE;
      attitudeValid = false;
      rpt.apogeeMs = met - APOGEE_CONFIRM_SAMPLES * 10;
      predictedApogee = rpt.maxAlt;
      if (rpt.burnoutMs != 0 && rpt.ejectMs == 0) rpt.bestDelay = (rpt.apogeeMs - rpt.burnoutMs) / 1000.0f;
      apogeeHadFix = gpsFix;
      apogeeLat = lastValidLat;
      apogeeLng = lastValidLng;
      Serial.printf(">> [EVENT] APOGEE DETECTED AT %.1f m\n", rpt.maxAlt);
    } else if (bmeOk && rpt.resets == 0 && met > FALSE_LAUNCH_MS && rpt.maxAlt < APOGEE_MIN_ALT_M) {
      flightState = STATE_STANDBY;    // A knock on the pad, not a launch
      launchSampleCnt = 0;
      attitudeValid = true;
      predictedApogee = 0.0f;
      memset(&rpt, 0, sizeof(rpt));
      Serial.println(">> [EVENT] FALSE LAUNCH, BACK TO STANDBY");
    }
    return;
  }

  // Descent
  int32_t openMs = max(rpt.apogeeMs, rpt.ejectMs) + CHUTE_OPEN_MS;
  if (chuteRefMs == 0 && met > openMs) {
    chuteRefMs = met;
    chuteRefAlt = aglM;
  }
  if (met > openMs && kfV < -FAST_DESCENT_MS) rpt.flags |= FLAG_FAST_DESCENT;

  float spin = sqrtf(gyroX * gyroX + gyroY * gyroY + gyroZ * gyroZ);
  bool isStillImu = !imuOk || (fabsf(totalG - 1.0f) < LANDED_G_TOLERANCE && spin < LANDED_SPIN_DPS);
  bool isStillAlt = !bmeOk || stillStartMs == 0 || fabsf(kfH - stillRefAlt) < LANDED_ALT_TOLERANCE_M;
  if (!isStillImu || !isStillAlt) {
    stillStartMs = 0;
  } else if (stillStartMs == 0) {
    stillStartMs = nowMs;
    stillRefAlt = kfH;
  }
  // Swinging in a tree or dragged by the parachute: steady altitude alone is enough, given longer
  if (altStillStartMs == 0 || fabsf(kfH - altStillRef) > 2.0f) {
    altStillStartMs = nowMs;
    altStillRef = kfH;
  }

  uint32_t landedAt = 0;
  if (stillStartMs != 0 && nowMs - stillStartMs > LANDING_STILL_MS) landedAt = stillStartMs;
  else if (bmeOk && nowMs - altStillStartMs > LANDING_ALT_STILL_MS) landedAt = altStillStartMs;
  if (landedAt == 0) return;

  flightState = STATE_LANDED;
  rpt.landMs = landedAt - launchMs;
  if (bmeOk && chuteRefMs != 0 && rpt.landMs - chuteRefMs > 1000) {
    rpt.descentRate = (chuteRefAlt - aglM) * 1000.0f / (rpt.landMs - chuteRefMs);
  }
  if (gpsFix && hasOrigin) {
    rpt.landDist = TinyGPSPlus::distanceBetween(originLat, originLng, lastValidLat, lastValidLng);
    rpt.landDeg  = TinyGPSPlus::courseTo(originLat, originLng, lastValidLat, lastValidLng);
    if (apogeeHadFix && rpt.landMs - rpt.apogeeMs > 3000) {
      rpt.driftSpeed = TinyGPSPlus::distanceBetween(apogeeLat, apogeeLng, lastValidLat, lastValidLng) *
                       1000.0f / (rpt.landMs - rpt.apogeeMs);
      rpt.driftDeg   = TinyGPSPlus::courseTo(apogeeLat, apogeeLng, lastValidLat, lastValidLng);
    }
  }
  rpt.lat = lastValidLat;
  rpt.lng = lastValidLng;
  Serial.println(">> [EVENT] TOUCHDOWN CONFIRMED");
}

// Kept in RTC memory, which survives a brownout or crash, so a mid-air reset can carry on
void saveResumePoint() {
  if (flightState != STATE_FLIGHT && flightState != STATE_APOGEE) {
    resume.magic = 0;
    return;
  }
  resume.state = flightState;
  resume.metMs = millis() - launchMs;
  resume.groundPressureHpa = groundPressureHpa;
  resume.padAlt = padAlt;
  resume.kfV = kfV;
  resume.padTempC = padTempC;
  resume.padDensity = padDensity;
  resume.originLat = originLat;
  resume.originLng = originLng;
  resume.hasOrigin = hasOrigin;
  resume.calOk = calOk;
  resume.accOffset = accOffset;
  resume.gyrOffset = gyrOffset;
  resume.rpt = rpt;
  resume.magic = RESUME_MAGIC;
}

bool canResume() {
  esp_reset_reason_t why = esp_reset_reason();
  bool crashed = why == ESP_RST_BROWNOUT || why == ESP_RST_PANIC || why == ESP_RST_INT_WDT ||
                 why == ESP_RST_TASK_WDT || why == ESP_RST_WDT;
  return crashed && resume.magic == RESUME_MAGIC &&
         (resume.state == STATE_FLIGHT || resume.state == STATE_APOGEE);
}

void restoreFlight() {
  flightState = (FlightState)resume.state;
  launchMs = millis() - resume.metMs;
  groundPressureHpa = resume.groundPressureHpa;
  padTempC = resume.padTempC;
  padDensity = resume.padDensity;
  originLat = resume.originLat;
  originLng = resume.originLng;
  hasOrigin = resume.hasOrigin;
  calOk = resume.calOk;
  imuCalibrated = resume.calOk;
  baroZeroed = true;
  accOffset = resume.accOffset;
  gyrOffset = resume.gyrOffset;
  rpt = resume.rpt;
  rpt.resets++;
  if (bmeOk) {
    float hpa = readBaroHpa();
    if (hpa > 0.0f) posZ = 44330.0f * (1.0f - powf(hpa / groundPressureHpa, 0.1903f));
  }
  resetAltitudeFilter();
  kfV = resume.kfV;
  kfP11 = 100.0f;
  padAlt = resume.padAlt;
  attitudeValid = false;    // Rotation during the reset is unknown
}

void zeroSensors() {
  if (bmeOk) {
    float hpa = readBaroHpa();
    baroZeroed = hpa > 0.0f;
    if (baroZeroed) groundPressureHpa = hpa;
  }
  if (imuOk) {
    calibrateImu();
    delay(50);              // Let the wider filter fill before levelling
    readSensors(0.0f);
    levelAttitude();
  }
  posX = posY = posZ = prevPosZ = 0.0f;
  velX = velY = velZ = 0.0f;
  resetAltitudeFilter();
  launchSampleCnt = 0;
  attitudeValid = true;
  hasOrigin = false;

  if (gps.location.isValid()) {
    originLat = gps.location.lat();
    originLng = gps.location.lng();
    lastValidLat = originLat;
    lastValidLng = originLng;
    hasOrigin = true;
  }
  if (bmeOk && !baroZeroed) calOk = false;
  if (imuOk || bmeOk) Serial.println((calOk || !imuOk) && (baroZeroed || !bmeOk) ? ">> [CAL] SENSORS ZEROED" : ">> [CAL] FAILED: keep it still and press ZERO");
}

void readBattery() {
#if CUSTOM_PCB
  float v = analogReadMilliVolts(BATTERY_PIN) * BATTERY_DIVIDER / 1000.0f;
  batteryV = batteryV == 0.0f ? v : batteryV + (v - batteryV) * 0.05f;   // Smoothed over about a second
#endif
}

void publishTelemetry() {
  Telemetry t;
  t.ms = millis();
  t.met = flightState == STATE_STANDBY ? 0 : flightState == STATE_LANDED ? rpt.landMs : t.ms - launchMs;
  t.state = flightState;
  t.fix = gpsFix;
  t.calOk = calOk;
  t.flags = rpt.flags | (imuOk ? 0 : FLAG_NO_IMU) | (bmeOk ? 0 : FLAG_NO_BARO);
  t.burnout = rpt.burnoutMs != 0;
  t.ejected = rpt.ejectMs != 0;
  t.sats = currentSats;
  t.lat = lastValidLat; t.lng = lastValidLng;
  t.posX = posX; t.posY = posY; t.rawAlt = posZ; t.rawVz = velZ;
  t.agl = aglM; t.vz = kfV; t.predicted = predictedApogee;
  t.totalG = totalG; t.linAx = rawLinAx; t.linAy = rawLinAy;
  t.ax = bodyAx; t.ay = bodyAy; t.az = bodyAz;
  t.gx = gyroX; t.gy = gyroY; t.gz = gyroZ;
  t.pitch = pitch; t.roll = roll; t.yaw = yaw; t.tilt = tiltDeg;
  t.tempC = tempC; t.humidity = humidityPct; t.pressure = currentPressureHpa;
  t.density = airDensity();
  t.gpsAlt = gps.altitude.meters();
  t.gpsSpeed = gps.speed.mps();
  t.hdop = gps.hdop.hdop();
  t.battV = batteryV;
  t.heading = noseHeading();
  t.rpt = rpt;

  portENTER_CRITICAL(&telemMux);
  telem = t;
  portEXIT_CRITICAL(&telemMux);

  if (!logQueue) return;
  const LogRow& row = t;
  if (xQueueSend(logQueue, &row, 0) != pdTRUE) {   // Full: drop the oldest row, never stall the sensors
    static LogRow discard;
    xQueueReceive(logQueue, &discard, 0);
    xQueueSend(logQueue, &row, 0);
    if (flightState != STATE_STANDBY) droppedRows = droppedRows + 1;
  }
}

void sensorTick(float dt) {
  static uint8_t gpsTick = 0;
  static uint8_t checkTick = 0;
  if (++checkTick >= BARO_EVERY_N || launchSampleCnt == 1 || (imuOk && !imuReadOk)) {   // A chip that lost power can look like a launch
    checkTick = 0;
    checkSensors();
  }
  readSensors(dt);
  updateAttitude(dt);
  updateAltitudeFilter(dt);
  updateLaunchDetection(dt);
  updateRodExit(dt);
  updateDeadReckoning(dt);
  if (++gpsTick >= GPS_EVERY_N) {
    gpsTick = 0;
    updateGPSFusion();
    readBattery();
#if CUSTOM_PCB
    updateCompass();
#endif
  }
  updateFlightState();
  saveResumePoint();
  publishTelemetry();
}

// Highest priority, so Wi-Fi pages and SD writes can no longer delay a sensor reading
void sensorTask(void*) {
  esp_task_wdt_add(NULL);
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(SENSOR_INTERVAL_MS));
    esp_task_wdt_reset();
    while (gpsSerial.available() > 0) gps.encode(gpsSerial.read());

    if (zeroRequested) {
      zeroRequested = false;
      if (flightState == STATE_STANDBY) {
        imuDrops = 0;
        baroDrops = 0;
        sdDrops = 0;
        zeroSensors();
      }
      wake = xTaskGetTickCount();
      lastUs = micros();
      continue;
    }

    uint32_t nowUs = micros();
    float dt = microsDelta(nowUs, lastUs) / 1e6f;
    lastUs = nowUs;
    if (dt > 0.5f) dt = SENSOR_INTERVAL_MS / 1000.0f;
    sensorTick(dt);
    if (xTaskGetTickCount() - wake > pdMS_TO_TICKS(100)) wake = xTaskGetTickCount();   // Reconnecting took a while; do not rush to catch up
  }
}

// ============================================================================
// SD CARD & FLASH STORAGE (runs only inside loggerTask)
// ============================================================================
void flushLog() {
  if (logLen == 0) return;
  File f = SD.open(currentLogFile, FILE_APPEND);
  size_t written = 0;
  if (f) {
    written = f.write((const uint8_t*)logBuf, logLen);
    f.close();
  }
  if (written != logLen) sdError = true;
  logLen = 0;
}

// SD.begin() only says that it failed, so walk through the card's start-up slowly and say where it stops
uint8_t sdCmd(uint8_t cmd, uint32_t arg, uint8_t crc) {
  SPI.transfer(0xFF);
  const uint8_t packet[] = {(uint8_t)(0x40 | cmd), (uint8_t)(arg >> 24), (uint8_t)(arg >> 16), (uint8_t)(arg >> 8), (uint8_t)arg, crc};
  for (uint8_t b : packet) SPI.transfer(b);
  uint8_t reply = 0xFF;
  for (uint8_t i = 0; i < 10 && (reply & 0x80); i++) reply = SPI.transfer(0xFF);
  return reply;
}

void printSdReason() {
  uint8_t reply = 0xFF, echo[4] = {0, 0, 0, 0}, ocr = 0, token = 0xFF, sign[2] = {0, 0};
  pinMode(SD_CS_PIN, OUTPUT);
  digitalWrite(SD_CS_PIN, HIGH);
  SPI.begin();
  SPI.beginTransaction(SPISettings(400000, MSBFIRST, SPI_MODE0));
  for (uint8_t i = 0; i < 20; i++) SPI.transfer(0xFF);
  digitalWrite(SD_CS_PIN, LOW);
  const char* stage = "reset (CMD0)";
  for (uint8_t i = 0; i < 3 && reply != 0x01; i++) reply = sdCmd(0, 0, 0x95);
  bool answered = reply != 0xFF;
  bool ok = reply == 0x01;
  if (ok) {
    stage = "voltage check (CMD8)";
    reply = sdCmd(8, 0x1AA, 0x87);
    if (reply == 0x01) for (uint8_t& b : echo) b = SPI.transfer(0xFF);
    ok = (reply == 0x01 && echo[2] == 0x01 && echo[3] == 0xAA) || reply == 0x05;   // 5 = old card without CMD8
  }
  if (ok) {
    stage = "power-up (ACMD41)";
    uint32_t t0 = millis();
    do {
      sdCmd(55, 0, 0x01);
      reply = sdCmd(41, 0x40000000, 0x01);
      if (reply != 0x00) delay(10);
    } while (reply != 0x00 && millis() - t0 < 1500);
    ok = reply == 0x00;
  }
  if (ok) {
    stage = "reading (CMD17)";
    reply = sdCmd(58, 0, 0x01);
    ocr = SPI.transfer(0xFF);
    for (uint8_t i = 0; i < 3; i++) SPI.transfer(0xFF);
    reply = sdCmd(17, 0, 0x01);
    uint32_t t0 = millis();
    while (reply == 0x00 && token == 0xFF && millis() - t0 < 500) token = SPI.transfer(0xFF);
    ok = token == 0xFE;
    for (uint16_t i = 0; ok && i < 512; i++) {
      uint8_t b = SPI.transfer(0xFF);
      if (i >= 510) sign[i - 510] = b;
    }
  }
  digitalWrite(SD_CS_PIN, HIGH);
  SPI.transfer(0xFF);
  SPI.endTransaction();

  if (!answered) {
    Serial.printf("[FAIL] SD card: no answer. Check the card is pushed in, 3.3V, GND, CS %u, CLK %u, MISO %u, MOSI %u\n",
                  SD_CS_PIN, SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  } else if (!ok) {
    Serial.printf("[FAIL] SD card: stopped at %s, reply 0x%02X, token 0x%02X, echo %02X%02X. Check its power and wires\n",
                  stage, reply, token, echo[2], echo[3]);
  } else if (sign[0] != 0x55 || sign[1] != 0xAA) {
    Serial.printf("[FAIL] SD card: readable, but sector 0 ends %02X%02X instead of 55AA. Bad wire, or not formatted as FAT32\n", sign[0], sign[1]);
  } else {
    Serial.printf("[FAIL] SD card: reads fine slowly (OCR 0x%02X) but will not mount at 1 MHz. Shorten its wires, or format it as FAT32\n", ocr);
  }
}

bool mountCard() {
  if (!SD.begin(SD_CS_PIN, SPI, 4000000) && !SD.begin(SD_CS_PIN, SPI, 1000000)) {   // Slower copes with long wires
    printSdReason();
    return false;
  }
  if (sdDrops > 0 && SD.exists(currentLogFile)) {   // Same card back after a dropout: carry on in the same file
    Serial.println("[OK] SD card back, still logging to: " + currentLogFile);
    sdOk = true;
    return true;
  }
  currentLogFile = getNextLogFilename();
  logNumber = currentLogFile.substring(8, 10).toInt();
  File f = SD.open(currentLogFile, FILE_WRITE);
  if (!f) {
    Serial.println("[FAIL] SD card: mounted, but could not create a file. Is it full or locked?");
    SD.end();
    return false;
  }
  f.println("t_ms,state,lat,lng,pos_x_m,pos_y_m,alt_m,vz_ms,total_g,lin_ax,lin_ay,pitch_deg,roll_deg,yaw_deg,temp_c,humidity_pct,"
            "agl_m,vz_filt_ms,pred_apogee_m,ax,ay,az,gx_dps,gy_dps,gz_dps,tilt_deg,press_hpa,"
            "sats,gps_alt_m,gps_speed_ms,hdop,burnout,ejected,flags,batt_v,heading_deg");
  f.close();
  Serial.println("[OK] SD card, logging to: " + currentLogFile);
  sdOk = true;
  return true;
}

void logTelemetryRow(const LogRow& t) {
  if (LOG_BUF_SIZE - logLen < LOG_ROW_MAX) flushLog();

  char latStr[16] = "";
  char lngStr[16] = "";
  if (t.fix) {
    snprintf(latStr, sizeof(latStr), "%.6f", t.lat);
    snprintf(lngStr, sizeof(lngStr), "%.6f", t.lng);
  }
  // The first 16 columns are unchanged, so older spreadsheets still work
  int n = snprintf(logBuf + logLen, LOG_BUF_SIZE - logLen,
                   "%lu,%u,%s,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.1f,"
                   "%.2f,%.2f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.3f,%d,%.1f,%.1f,%.1f,%d,%d,%u,%.2f,%.0f\n",
                   (unsigned long)t.ms, (unsigned)t.state, latStr, lngStr,
                   t.posX, t.posY, t.rawAlt, t.rawVz, t.totalG,
                   t.linAx, t.linAy, t.pitch, t.roll, t.yaw, t.tempC, t.humidity,
                   t.agl, t.vz, t.predicted, t.ax, t.ay, t.az, t.gx, t.gy, t.gz, t.tilt, t.pressure,
                   t.sats, t.gpsAlt, t.gpsSpeed, t.hdop,
                   t.burnout, t.ejected, (unsigned)t.flags, t.battV, t.heading);
  if (n > 0) logLen = min(logLen + (size_t)n, LOG_BUF_SIZE - 1);
}

void appendFlightSummary(const FlightReport& r) {
  bool isNew = !SD.exists(SUMMARY_FILE);
  File f = SD.open(SUMMARY_FILE, FILE_APPEND);
  if (!f) {
    sdError = true;
    return;
  }
  if (isNew) {
    f.println("log,apogee_m,max_speed_ms,max_mach,max_q_pa,max_g,rod_exit_ms,max_spin_dps,burnout_s,burnout_alt_m,"
              "burnout_tilt_deg,apogee_s,ejection_s,best_delay_s,landing_s,descent_ms,wind_drift_ms,wind_drift_to_deg,"
              "landing_dist_m,landing_bearing_deg,lat,lng,flags,resets");
  }
  f.printf("%u,%.1f,%.1f,%.3f,%.0f,%.2f,%.1f,%.0f,%.2f,%.1f,%.1f,%.2f,%.2f,%.1f,%.2f,%.1f,%.1f,%.0f,%.0f,%.0f,%.6f,%.6f,%u,%u\n",
           (unsigned)r.logNum, r.maxAlt, r.maxVz, r.maxMach, r.maxQPa, r.maxG, r.rodExitSpeed, r.maxSpinDps,
           r.burnoutMs / 1000.0f, r.burnoutAlt, r.burnoutTilt, r.apogeeMs / 1000.0f, r.ejectMs / 1000.0f, r.bestDelay,
           r.landMs / 1000.0f, r.descentRate, r.driftSpeed, r.driftDeg, r.landDist, r.landDeg,
           r.lat, r.lng, (unsigned)r.flags, (unsigned)r.resets);
  f.close();
}

// Handles the rows waiting in the queue, then anything due for flash
void loggerTick() {
  static LogRow t;
  static uint32_t rowCount = 0;
  static uint32_t lastFlashSaveMs = 0;
  static uint32_t lastSdTryMs = 0;
  static uint8_t  savedState = STATE_STANDBY;

  // On the pad the newest second stays queued, so a launch is logged at full rate from 1 s before it
  Telemetry now = latestTelemetry();
  UBaseType_t keep = now.state == STATE_STANDBY ? PRELAUNCH_ROWS : 0;
  while (uxQueueMessagesWaiting(logQueue) > keep && xQueueReceive(logQueue, &t, 0) == pdTRUE) {
    uint32_t every = now.state == STATE_STANDBY ? 10 : t.state == STATE_LANDED ? 100 : 1;
    if (sdOk && rowCount++ % every == 0) logTelemetryRow(t);
  }
  uint32_t nowMs = millis();
  if (now.state == STATE_STANDBY && (!sdOk || sdError) && nowMs - lastSdTryMs >= SENSOR_RETRY_MS) {
    if (sdOk) {
      Serial.println("[LOST] SD card stopped accepting data. Check its wires.");
      SD.end();
      sdOk = false;
      sdDrops = sdDrops + 1;
    }
    logLen = 0;
    sdError = false;
    mountCard();
    lastSdTryMs = millis();
  }
  if (nowMs - lastLogFlushMs >= LOG_FLUSH_INTERVAL_MS) {
    flushLog();
    lastLogFlushMs = nowMs;
  }

  bool descending = now.state == STATE_APOGEE || now.state == STATE_LANDED;
  bool changed = now.state != savedState;
  if (descending && (changed || nowMs - lastFlashSaveMs > 5000)) {
    if (now.fix) {
      prefs.putDouble("lat", now.lat);
      prefs.putDouble("lng", now.lng);
    }
    if (changed || now.state == STATE_APOGEE) prefs.putBytes("report", &now.rpt, sizeof(now.rpt));
    lastFlashSaveMs = nowMs;
  }
  if (changed && now.state == STATE_LANDED && sdOk) appendFlightSummary(now.rpt);
  savedState = now.state;
  if (magSave && now.state == STATE_STANDBY) {
    magSave = false;
    prefs.putBytes("mag", &magOffset, sizeof(magOffset));
  }
}

void loggerTask(void*) {
  for (;;) {
    loggerTick();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ============================================================================
// STATUS LIGHT
// ============================================================================
bool padReady(const Telemetry& t) {
  return bmeOk && imuOk && sdOk && !sdError && t.calOk && t.tilt < PAD_MAX_TILT_DEG &&
         imuDrops + baroDrops + sdDrops == 0 &&
         (t.battV < 0.5f || t.battV >= BATTERY_LOW_V);   // Near 0 means no battery: running from USB
}

// Pad: one short blink every 2 s = ready, rapid = not ready. Flight: solid.
// Landed: blinks out peak altitude in metres, digit by digit (ten blinks = 0).
bool statusLight(const Telemetry& t) {
  if (t.state == STATE_STANDBY) return padReady(t) ? t.ms % 2000 < 100 : t.ms % 200 < 100;
  if (t.state != STATE_LANDED) return true;

  char digits[8];
  snprintf(digits, sizeof(digits), "%d", (int)lroundf(t.rpt.maxAlt));
  uint32_t total = 2500;
  for (char* c = digits; *c; c++) total += (*c == '0' ? 10 : *c - '0') * 400 + 1000;
  uint32_t at = t.ms % total;
  for (char* c = digits; *c; c++) {
    uint32_t blinks = (*c == '0' ? 10 : *c - '0') * 400;
    if (at < blinks) return at % 400 < 200;
    if (at < blinks + 1000) return false;
    at -= blinks + 1000;
  }
  return false;
}

#if CUSTOM_PCB
// This board has no light, so the buzzer does its job. Pad: one chirp every 3 s = ready,
// three = not ready. Silent in flight. Landed: beeps out the peak altitude, which also helps find it.
bool buzzerOn(const Telemetry& t) {
  if (t.state == STATE_LANDED) return statusLight(t);
  if (t.state != STATE_STANDBY) return false;
  uint32_t at = t.ms % 3000;
  return at < (padReady(t) ? 150 : 750) && at % 300 < 150;
}

// ============================================================================
// LIVE RADIO (runs only inside radioTask)
// ============================================================================
// The settings and RadioPacket must match ground-station/ground-station.ino
constexpr float   LORA_FREQ_MHZ = 915.0f;
constexpr float   LORA_BW_KHZ   = 500.0f;   // US rules ask for at least 500 kHz on a fixed frequency at this power
constexpr uint8_t LORA_SF       = 9;
constexpr uint8_t LORA_CR       = 5;
constexpr int8_t  LORA_DBM      = 22;
constexpr uint8_t PACKET_MAGIC  = 0x4E;
constexpr uint8_t PACKET_VERSION = 1;

// An SD card keeps driving the shared MISO wire until it is clocked once more after it is deselected
struct SharedSpiHal : ArduinoHal {
  using ArduinoHal::ArduinoHal;
  void spiBeginTransaction() override {
    SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));   // Also waits for the SD card's turn to end
    SPI.transfer(0xFF);
  }
};
SharedSpiHal radioHal(SPI);
LLCC68 radio = new Module(&radioHal, LORA_CS_PIN, RADIOLIB_NC, RADIOLIB_NC, LORA_BUSY_PIN);

RadioPacket makePacket(const Telemetry& t, uint16_t seq) {
  RadioPacket p = {};
  p.magic = PACKET_MAGIC;
  p.version = PACKET_VERSION;
  p.seq = seq;
  p.metMs = t.met;
  p.state = t.state;
  p.status = (imuOk ? 1 : 0) | (bmeOk ? 2 : 0) | (sdOk && !sdError ? 4 : 0) | (t.fix ? 8 : 0) |
             (padReady(t) ? 16 : 0) | (t.burnout ? 32 : 0) | (t.ejected ? 64 : 0);
  p.flags = t.flags;
  p.sats = t.sats;
  p.alt = t.agl; p.vz = t.vz; p.g = t.totalG; p.maxAlt = t.rpt.maxAlt;
  p.tiltDeg = lroundf(t.tilt);
  p.headingDeg = lroundf(t.heading);
  p.tempC10 = lroundf(t.tempC * 10.0f);
  p.battMv = lroundf(t.battV * 1000.0f);
  p.lat = lround(t.lat * 1e7); p.lng = lround(t.lng * 1e7);
  p.gpsAlt = t.gpsAlt;
  return p;
}

bool startRadio() {
  static bool withTcxo = false;      // The module's data sheet does not say which clock it has, so try both
  radio.tcxoVoltage = withTcxo ? RadioLibTCXOVoltage_t::Voltage1V8 : RadioLibTCXOVoltage_t::VoltageNone;
  withTcxo = !withTcxo;
  ConfigLoRa_t cfg;
  cfg.frequency = LORA_FREQ_MHZ;
  cfg.bandwidth = LORA_BW_KHZ;
  cfg.spreadingFactor = LORA_SF;
  cfg.codingRate = LORA_CR;
  cfg.power = LORA_DBM;
  int16_t err = radio.begin(cfg);
  if (err == RADIOLIB_ERR_NONE) err = radio.setDio2AsRfSwitch(true);
  if (err == RADIOLIB_ERR_NONE) Serial.println("[OK] Live radio sending");
  else Serial.printf("[FAIL] Live radio: error %d\n", err);
  return err == RADIOLIB_ERR_NONE;
}

void radioTask(void*) {
  uint16_t seq = 0;
  for (;;) {
    if (radioState != 1) {
      radioState = startRadio();
      if (radioState != 1) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        continue;
      }
    }
    Telemetry t = latestTelemetry();
    uint32_t startMs = millis();
    RadioPacket p = makePacket(t, seq++);
    bool sent = radio.startTransmit((uint8_t*)&p, sizeof(p)) == RADIOLIB_ERR_NONE;
    if (sent) {
      vTaskDelay(pdMS_TO_TICKS(radio.getTimeOnAir(sizeof(p)) / 1000 + 10));
      sent = radio.checkIrq(RADIOLIB_IRQ_TX_DONE) == 1;
      radio.finishTransmit();
    }
    if (!sent) {
      radioState = 0;
      Serial.println("[LOST] Live radio stopped sending, restarting it");
      continue;
    }
    bool flying = t.state == STATE_FLIGHT || t.state == STATE_APOGEE;
    uint32_t every = flying ? 200 : 1000, took = millis() - startMs;
    if (took < every) vTaskDelay(pdMS_TO_TICKS(every - took));
  }
}
#endif

// ============================================================================
// SETUP & MAIN LOOP
// ============================================================================
void setup() {
#if CUSTOM_PCB
  Serial.setTxBufferSize(2048);
  Serial.setTxTimeoutMs(0);          // Never wait for a computer that has stopped listening
  ledcAttach(BUZZER_PIN, BUZZER_HZ, 8);
  pinMode(LORA_CS_PIN, OUTPUT);      // Keep the radio off the shared bus while the SD card starts
  digitalWrite(LORA_CS_PIN, HIGH);
#else
  pinMode(STATUS_LED_PIN, OUTPUT);
#endif
  Serial.begin(115200);
  SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN);
  bool resuming = canResume();
  if (!resuming) delay(400);
  logQueue = xQueueCreate(LOG_QUEUE_ROWS, sizeof(LogRow));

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
  if (prefs.getBytesLength("report") == sizeof(lastReport)) {
    prefs.getBytes("report", &lastReport, sizeof(lastReport));
  }

  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  // Look for the sensors until both are up; anything still missing is retried on the pad
  uint32_t searchStart = millis();
  do {
    connectSensors();
    esp_task_wdt_reset();
    if (!(imuOk && bmeOk)) delay(300);
  } while (!(imuOk && bmeOk) && millis() - searchStart < (resuming ? 500 : SENSOR_WAIT_MS));

  mountCard();
  esp_task_wdt_reset();

  if (resuming) {
    restoreFlight();
    Serial.println("[RESUME] Reset in flight, carrying on");
  } else if (imuOk || bmeOk) {
    Serial.println("[CAL] Keep it still...");
    delay(1500);
    zeroSensors();
  }

  // Sensors first, so a mid-air restart is recording again before Wi-Fi comes up
  if (logQueue) {
    xTaskCreatePinnedToCore(loggerTask, "logger", 8192, NULL, 2, NULL, APP_CORE);
  } else {
    sdError = true;
    Serial.println("[ERR] Not enough memory for the log queue.");
  }
  xTaskCreatePinnedToCore(sensorTask, "sensors", 8192, NULL, 3, NULL, APP_CORE);
#if CUSTOM_PCB
  xTaskCreatePinnedToCore(radioTask, "radio", 6144, NULL, 1, NULL, APP_CORE);
#endif
  setupGps();

  const char* headerKeys[] = {"X-Zero-Token"};
  server.collectHeaders(headerKeys, 1);

  WiFi.softAP(AP_SSID, AP_PASS);
  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.on("/zero", HTTP_POST, handleZero);
  server.on("/download", handleDownload);
  server.on("/report", handleReport);
  server.on("/trace", handleTrace);
  server.begin();

  lastSerialMs = millis();
  Serial.println("[ONLINE] Mission Control ready at http://192.168.4.1");
}

void loop() {
  esp_task_wdt_reset();
  server.handleClient();

  Telemetry t = latestTelemetry();
#if CUSTOM_PCB
  ledcWrite(BUZZER_PIN, buzzerOn(t) ? 128 : 0);
#else
  digitalWrite(STATUS_LED_PIN, statusLight(t));
#endif

  uint32_t nowMs = millis();
  if (nowMs - lastSerialMs >= SERIAL_INTERVAL_MS) {
    lastSerialMs = nowMs;
    const char* stateNames[] = {"STANDBY", "FLIGHT", "APOGEE", "LANDED"};
    Serial.printf("[%s] Pos: %.1f,%.1f,%.1fm | LinA: %.2f,%.2f | P/R/Y: %.1f/%.1f/%.1f | GPS: %d sats%s%s%s%s\n",
                  stateNames[t.state], t.posX, t.posY, t.agl, t.linAx, t.linAy,
                  t.pitch, t.roll, t.yaw, t.sats,
                  imuOk ? "" : " [NO IMU]", bmeOk ? "" : " [NO BARO]", sdOk ? "" : " [NO SD]",
                  sdError ? " [SD_ERR]" : "");
  }
  delay(2);
}
