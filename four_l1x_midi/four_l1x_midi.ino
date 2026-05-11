// Four VL53L1X - two on Wire (18/19), two on Wire1 (29/30)
// MIDI CC output + moving average + debug levels
//
// Wire  S1: XSHUT pin 20 → 0x30  CC1  ch1
// Wire  S2: XSHUT pin 21 → 0x31  CC2  ch1
// Wire1 S3: XSHUT pin 2  → 0x30  CC3  ch1
// Wire1 S4: XSHUT pin 3  → 0x31  CC4  ch1
//
// Distance mapping: 2000mm = MIDI 1, <=50mm = MIDI 127, out of range = 0
//
// Debug levels (send via Serial):
//   0 = silent (MIDI only)
//   1 = distances only (plotter friendly, tab separated)
//   2 = distance + status + MIDI value (default)
//
// Serial commands:
//   0/1/2       = set debug level
//   r<ms>       = set print interval e.g. r300

#include <Wire.h>
#include "Adafruit_VL53L1X.h"

#define XSHUT_1  23   // Wire
#define XSHUT_2  22   // Wire
#define XSHUT_3   20   // Wire1
#define XSHUT_4   21   // Wire1
#define IRQ_PIN  -1
#define LED_PIN  13

// ── tuning ────────────────────────────────────────────────────────────────────
const int16_t  DIST_MIN_MM     = 50;
const int16_t  DIST_MAX_MM     = 2000;
const int      MA_WINDOW       = 4;
const uint8_t  MIDI_CHANNEL    = 1;
const uint8_t  MIDI_CC_BASE    = 1;   // S1=CC1, S2=CC2, S3=CC3, S4=CC4

// ── runtime settings ─────────────────────────────────────────────────────────
uint8_t  debugLevel      = 2;
uint32_t printIntervalMs = 300;

// ── sensors ───────────────────────────────────────────────────────────────────
Adafruit_VL53L1X vl53_1 = Adafruit_VL53L1X(XSHUT_1, IRQ_PIN);  // Wire
Adafruit_VL53L1X vl53_2 = Adafruit_VL53L1X(XSHUT_2, IRQ_PIN);  // Wire
Adafruit_VL53L1X vl53_3 = Adafruit_VL53L1X(XSHUT_3, IRQ_PIN);  // Wire1
Adafruit_VL53L1X vl53_4 = Adafruit_VL53L1X(XSHUT_4, IRQ_PIN);  // Wire1

// ── per-sensor state ──────────────────────────────────────────────────────────
struct SensorState {
  int16_t  raw        = -1;
  int16_t  maBuf[8];
  uint8_t  maCount    = 0;
  uint8_t  maIdx      = 0;
  uint8_t  midiLast   = 255;
  uint8_t  vl_status  = 0;
};

SensorState ss[4];

// ── moving average ────────────────────────────────────────────────────────────
void maPush(SensorState &s, int16_t v) {
  s.maBuf[s.maIdx] = v;
  s.maIdx = (s.maIdx + 1) % MA_WINDOW;
  if (s.maCount < MA_WINDOW) s.maCount++;
}

int16_t maAvg(SensorState &s) {
  if (s.maCount == 0) return -1;
  int32_t sum = 0;
  for (int i = 0; i < s.maCount; i++) sum += s.maBuf[i];
  return sum / s.maCount;
}

// ── distance → MIDI 0-127 ─────────────────────────────────────────────────────
uint8_t distToMidi(int16_t mm) {
  if (mm < 0)            return 0;
  if (mm > DIST_MAX_MM)  return 0;
  if (mm <= DIST_MIN_MM) return 127;
  float t = (float)(DIST_MAX_MM - mm) / (float)(DIST_MAX_MM - DIST_MIN_MM);
  return (uint8_t)(1 + t * 126);
}

// ── MIDI ──────────────────────────────────────────────────────────────────────
void sendCC(uint8_t ch, uint8_t cc, uint8_t val) {
  usbMIDI.sendControlChange(cc, val, ch);
}

// ── serial commands ───────────────────────────────────────────────────────────
void checkSerial() {
  static char buf[16];
  static uint8_t len = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len == 0) continue;
      buf[len] = '\0';
      if (len == 1 && buf[0] >= '0' && buf[0] <= '2') {
        debugLevel = buf[0] - '0';
        Serial.print("# debug="); Serial.println(debugLevel);
      } else if (buf[0] == 'r' || buf[0] == 'R') {
        long v = atol(&buf[1]);
        if (v >= 0 && v <= 60000) {
          printIntervalMs = v;
          Serial.print("# print_interval="); Serial.print(printIntervalMs); Serial.println("ms");
        }
      } else {
        Serial.println("# cmds: 0/1/2=debug, r<ms>=print interval");
      }
      len = 0;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

// ── helpers ───────────────────────────────────────────────────────────────────
void haltBlink() {
  while (1) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
}

const char* statusStr(uint8_t s) {
  switch (s) {
    case 0:  return "OK";       case 1:  return "SIGMA";
    case 2:  return "SIG_FAIL"; case 4:  return "OOB";
    case 5:  return "HW_FAIL";  case 7:  return "WRAP";
    case 8:  return "PROC_FAIL";case 14: return "INVALID";
    default: return "UNK";
  }
}

void initSensor(Adafruit_VL53L1X &sensor, uint8_t xshut,
                uint8_t addr, TwoWire &wire, const char* name) {
  digitalWrite(xshut, HIGH);
  delay(10);
  if (!sensor.begin(0x29, &wire)) {
    Serial.print("# "); Serial.print(name);
    Serial.print(" init failed: "); Serial.println(sensor.vl_status);
    haltBlink();
  }
  if (addr != 0x29) {
    sensor.VL53L1X_SetI2CAddress(addr << 1);
    delay(100);
  }
  sensor.startRanging();
  sensor.setTimingBudget(33);
  Serial.print("# "); Serial.print(name);
  Serial.print(" OK at 0x"); Serial.println(addr, HEX);
}

// ── poll one sensor ───────────────────────────────────────────────────────────
void pollSensor(Adafruit_VL53L1X &sensor, SensorState &s, uint8_t ccNum) {
  if (!sensor.dataReady()) return;
  int16_t d = sensor.distance();
  s.vl_status = sensor.vl_status;
  sensor.clearInterrupt();

  if (s.vl_status == 0 && d > 0) {
    s.raw = d;
    maPush(s, d);
  } else {
    s.raw = -1;
  }

  uint8_t mval = distToMidi(maAvg(s));
  if (mval != s.midiLast) {
    sendCC(MIDI_CHANNEL, ccNum, mval);
    s.midiLast = mval;
  }
}

// ── setup ─────────────────────────────────────────────────────────────────────
void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  Serial.println("# === Four L1X MIDI (2x Wire, 2x Wire1) ===");
  Serial.print("# dist="); Serial.print(DIST_MIN_MM);
  Serial.print("-"); Serial.print(DIST_MAX_MM);
  Serial.print("mm  ma="); Serial.print(MA_WINDOW);
  Serial.print("  cc="); Serial.print(MIDI_CC_BASE);
  Serial.print("-"); Serial.print(MIDI_CC_BASE + 3);
  Serial.print("  ch="); Serial.println(MIDI_CHANNEL);
  Serial.println("# cmds: 0/1/2=debug, r<ms>=print interval");

  // Hold all in reset
  pinMode(XSHUT_1, OUTPUT); digitalWrite(XSHUT_1, LOW);
  pinMode(XSHUT_2, OUTPUT); digitalWrite(XSHUT_2, LOW);
  pinMode(XSHUT_3, OUTPUT); digitalWrite(XSHUT_3, LOW);
  pinMode(XSHUT_4, OUTPUT); digitalWrite(XSHUT_4, LOW);
  delay(10);

  // Wire - S1, S2
  Wire.begin();
  Wire.setClock(400000);
  delay(10);
  initSensor(vl53_1, XSHUT_1, 0x30, Wire,  "S1(Wire)");
  initSensor(vl53_2, XSHUT_2, 0x31, Wire,  "S2(Wire)");

  // Wire1 - S3, S4
  Wire1.begin();
  Wire1.setClock(400000);
  delay(10);
  initSensor(vl53_3, XSHUT_3, 0x30, Wire1, "S3(Wire1)");
  initSensor(vl53_4, XSHUT_4, 0x31, Wire1, "S4(Wire1)");

  Serial.println("# ranging started");
  digitalWrite(LED_PIN, HIGH);
}

// ── loop ──────────────────────────────────────────────────────────────────────
void loop() {
  checkSerial();

  pollSensor(vl53_1, ss[0], MIDI_CC_BASE);
  pollSensor(vl53_2, ss[1], MIDI_CC_BASE + 1);
  pollSensor(vl53_3, ss[2], MIDI_CC_BASE + 2);
  pollSensor(vl53_4, ss[3], MIDI_CC_BASE + 3);

  usbMIDI.read();

  if (debugLevel == 0) return;

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint < printIntervalMs) return;
  lastPrint = millis();

  if (debugLevel == 1) {
    Serial.print(maAvg(ss[0])); Serial.print("\t");
    Serial.print(maAvg(ss[1])); Serial.print("\t");
    Serial.print(maAvg(ss[2])); Serial.print("\t");
    Serial.println(maAvg(ss[3]));
    return;
  }

  // debug 2
  for (int i = 0; i < 4; i++) {
    Serial.print("S"); Serial.print(i + 1); Serial.print(": ");
    int16_t sm = maAvg(ss[i]);
    if (sm < 0) Serial.print("---");
    else { Serial.print(sm); Serial.print("mm"); }
    Serial.print(" raw=");
    if (ss[i].raw < 0) Serial.print("---");
    else { Serial.print(ss[i].raw); Serial.print("mm"); }
    Serial.print(" st="); Serial.print(statusStr(ss[i].vl_status));
    Serial.print(" midi="); Serial.print(ss[i].midiLast == 255 ? 0 : ss[i].midiLast);
    Serial.print("  ");
  }
  Serial.println();
}
