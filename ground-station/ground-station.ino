// Ground station for the N-1 rocket: receives the live radio data and passes it to a laptop over USB.
// Board: Heltec WiFi LoRa 32 V3 or V4, 915 MHz. Library: RadioLib 8 or newer.
// Every packet becomes one CSV line. Lines that start with # are messages.
#include <SPI.h>
#include <RadioLib.h>

// These settings and RadioPacket must match the "LIVE RADIO" section of the flight code
constexpr float   LORA_FREQ_MHZ = 915.0f;
constexpr float   LORA_BW_KHZ   = 500.0f;
constexpr uint8_t LORA_SF       = 9;
constexpr uint8_t LORA_CR       = 5;
constexpr uint8_t PACKET_MAGIC  = 0x4E;
constexpr uint8_t PACKET_VERSION = 1;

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

const char* STATES[] = {"STANDBY", "FLIGHT", "APOGEE", "LANDED"};

SX1262 radio = new Module(8, 14, 12, 13);   // CS, DIO1, RESET, BUSY
volatile bool received = false;
bool     anyPacket = false;
uint16_t lastSeq = 0;
uint32_t lost = 0;
uint32_t lastPacketMs = 0, lastNoticeMs = 0;
uint8_t  lastState = 0;

void IRAM_ATTR onReceive() { received = true; }

void setup() {
  Serial.begin(115200);
  delay(1000);

  // The V4 has an antenna amplifier that has to be switched to receive. The V3 leaves these pins unused.
  pinMode(7, OUTPUT);  digitalWrite(7, HIGH);   // Amplifier power
  pinMode(2, OUTPUT);  digitalWrite(2, HIGH);   // Amplifier on
  pinMode(5, OUTPUT);  digitalWrite(5, LOW);    // Receive

  SPI.begin(9, 11, 10);                         // SCK, MISO, MOSI
  ConfigLoRa_t cfg;
  cfg.frequency = LORA_FREQ_MHZ;
  cfg.bandwidth = LORA_BW_KHZ;
  cfg.spreadingFactor = LORA_SF;
  cfg.codingRate = LORA_CR;
  radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V8;
  int16_t err;
  while ((err = radio.begin(cfg)) != RADIOLIB_ERR_NONE) {
    Serial.printf("# Radio did not start, error %d. Is the board a Heltec V3 or V4?\n", err);
    delay(3000);
  }
  radio.setDio2AsRfSwitch(true);
  radio.setRxBoostedGainMode(true);
  radio.setDio1Action(onReceive);
  radio.startReceive();

  Serial.println("# Ground station ready, waiting for the rocket");
  Serial.println("state,met_s,alt_m,vz_ms,g,max_alt_m,tilt_deg,heading_deg,temp_c,batt_v,lat,lng,gps_alt_m,sats,"
                 "gps_fix,ready,burnout,ejected,sensors_ok,flags,rssi_dbm,snr_db,lost_packets");
}

void loop() {
  if (!received) {
    if (anyPacket && millis() - lastPacketMs > 5000 && millis() - lastNoticeMs > 5000) {
      lastNoticeMs = millis();
      Serial.printf("# No data for %lu s\n", (unsigned long)((millis() - lastPacketMs) / 1000));
    }
    delay(1);
    return;
  }
  received = false;

  RadioPacket p;
  bool ours = radio.getPacketLength() == sizeof(p) &&
              radio.readData((uint8_t*)&p, sizeof(p)) == RADIOLIB_ERR_NONE &&   // Also checks the packet's CRC
              p.magic == PACKET_MAGIC && p.version == PACKET_VERSION && p.state <= 3;
  float rssi = radio.getRSSI(), snr = radio.getSNR();
  radio.startReceive();
  if (!ours) return;

  uint16_t gap = p.seq - lastSeq;
  if (anyPacket && gap > 0 && gap < 1000) lost += gap - 1;   // A bigger jump means the rocket restarted
  lastSeq = p.seq;
  lastPacketMs = millis();

  Serial.printf("%s,%.1f,%.1f,%.1f,%.2f,%.1f,%d,%d,%.1f,%.2f,%.7f,%.7f,%.1f,%u,%d,%d,%d,%d,%d,%u,%.0f,%.1f,%lu\n",
                STATES[p.state], p.metMs / 1000.0f, p.alt, p.vz, p.g, p.maxAlt, p.tiltDeg, p.headingDeg, p.tempC10 / 10.0f,
                p.battMv / 1000.0f, p.lat / 1e7, p.lng / 1e7, p.gpsAlt, p.sats,
                (p.status & 8) != 0, (p.status & 16) != 0, (p.status & 32) != 0, (p.status & 64) != 0,
                (p.status & 7) == 7, p.flags, rssi, snr, (unsigned long)lost);

  if (anyPacket && p.state != lastState) {
    Serial.printf("# %s\n", STATES[p.state]);
    if (p.state == 3 && p.lat != 0) {
      Serial.printf("# Find it here: https://maps.google.com/?q=%.7f,%.7f\n", p.lat / 1e7, p.lng / 1e7);
    }
  }
  lastState = p.state;
  anyPacket = true;
}
