// Four VL53L1X - two on Wire (18/19), two on Wire1 (29/30)
// S1+S3 merged → CC1, S2 → CC2, S4 → CC3
//
// Wire  S1: XSHUT pin 23 → 0x30
// Wire  S2: XSHUT pin 22 → 0x31
// Wire1 S3: XSHUT pin 20 → 0x30
// Wire1 S4: XSHUT pin 21 → 0x31
//
// Merge logic (S1+S3 → CC1):
//   Both in range  → closer feeds shared MA
//   One in range   → that one feeds MA
//   Neither        → send 0 (only if changed)
//
// Debug levels:
//   0 = silent (MIDI only)
//   1 = tab separated smoothed values (plotter)
//   2 = full detail (default)
//
// Serial commands:
//   0/1/2       = debug level
//   r<ms>       = print interval e.g. r300

#include <Wire.h>
#include "Adafruit_VL53L1X.h"

#define XSHUT_1  23
#define XSHUT_2  22
#define XSHUT_3  20
#define XSHUT_4  21
#define IRQ_PIN  -1
#define LED_PIN  13

const int16_t  DIST_MIN_MM     = 50;
const int16_t  DIST_MAX_MM     = 2000;
const int      MA_WINDOW       = 4;
const uint8_t  MIDI_CHANNEL    = 1;
const uint8_t  MIDI_CC_S1S3   = 2;   // S1+S3 merged
const uint8_t  MIDI_CC_S2     = 1;   // S2
const uint8_t  MIDI_CC_S4     = 3;   // S4

uint8_t  debugLevel      = 0;
uint32_t printIntervalMs = 300;

Adafruit_VL53L1X vl53_1 = Adafruit_VL53L1X(XSHUT_1, IRQ_PIN);
Adafruit_VL53L1X vl53_2 = Adafruit_VL53L1X(XSHUT_2, IRQ_PIN);
Adafruit_VL53L1X vl53_3 = Adafruit_VL53L1X(XSHUT_3, IRQ_PIN);
Adafruit_VL53L1X vl53_4 = Adafruit_VL53L1X(XSHUT_4, IRQ_PIN);

// ── per-sensor raw state ───────────────────────────────────────────────────────
struct SensorRaw {
  int16_t  dist      = -1;   // latest valid distance, -1 = no reading
  uint8_t  vl_status = 0;
};

SensorRaw sr[4];   // sr[0]=S1, sr[1]=S2, sr[2]=S3, sr[3]=S4

// ── per-CC output state ────────────────────────────────────────────────────────
struct CCState {
  int16_t  maBuf[8];
  uint8_t  maCount  = 0;
  uint8_t  maIdx    = 0;
  uint8_t  midiLast = 255;   // 255 = never sent
};

CCState cc[3];   // cc[0]=CC1(S1+S3), cc[1]=CC2(S2), cc[2]=CC3(S4)

// ── moving average ────────────────────────────────────────────────────────────
void maPush(CCState &c, int16_t v) {
  c.maBuf[c.maIdx] = v;
  c.maIdx = (c.maIdx + 1) % MA_WINDOW;
  if (c.maCount < MA_WINDOW) c.maCount++;
}

int16_t maAvg(CCState &c) {
  if (c.maCount == 0) return -1;
  int32_t sum = 0;
  for (int i = 0; i < c.maCount; i++) sum += c.maBuf[i];
  return sum / c.maCount;
}

void maReset(CCState &c) {
  c.maCount = 0;
  c.maIdx   = 0;
}

// ── distance → MIDI ───────────────────────────────────────────────────────────
uint8_t distToMidi(int16_t mm) {
  if (mm < 0)            return 0;
  if (mm > DIST_MAX_MM)  return 0;
  if (mm <= DIST_MIN_MM) return 127;
  float t = (float)(DIST_MAX_MM - mm) / (float)(DIST_MAX_MM - DIST_MIN_MM);
  return (uint8_t)(1 + t * 126);
}

void sendCC(uint8_t ccNum, uint8_t val) {
  usbMIDI.sendControlChange(ccNum, val, MIDI_CHANNEL);
}

// ── check if distance is in valid range ───────────────────────────────────────
bool inRange(int16_t mm) {
  return mm > 0 && mm >= DIST_MIN_MM && mm <= DIST_MAX_MM;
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

// ── poll raw sensor ───────────────────────────────────────────────────────────
void pollRaw(Adafruit_VL53L1X &sensor, SensorRaw &s) {
  if (!sensor.dataReady()) return;
  int16_t d = sensor.distance();
  s.vl_status = sensor.vl_status;
  sensor.clearInterrupt();
  s.dist = (s.vl_status == 0 && d > 0) ? d : -1;
}

// ── update a single CC from one sensor ───────────────────────────────────────
void updateCC(CCState &c, uint8_t ccNum, int16_t dist) {
  if (inRange(dist)) {
    maPush(c, dist);
  } else {
    maReset(c);
  }
  uint8_t mval = inRange(dist) ? distToMidi(maAvg(c)) : 0;
  if (mval != c.midiLast) {
    sendCC(ccNum, mval);
    c.midiLast = mval;
  }
}

// ── update merged CC from two sensors (closer wins) ──────────────────────────
void updateMergedCC(CCState &c, uint8_t ccNum, int16_t dA, int16_t dB) {
  bool aOk = inRange(dA);
  bool bOk = inRange(dB);

  int16_t best = -1;
  if (aOk && bOk)       best = min(dA, dB);   // closer wins
  else if (aOk)         best = dA;
  else if (bOk)         best = dB;

  if (best > 0) {
    maPush(c, best);
  } else {
    maReset(c);
  }

  uint8_t mval = (best > 0) ? distToMidi(maAvg(c)) : 0;
  if (mval != c.midiLast) {
    sendCC(ccNum, mval);
    c.midiLast = mval;
  }
}

// ── setup ─────────────────────────────────────────────────────────────────────
void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}

  Serial.println("# === 4x L1X: S1+S3→CC1, S2→CC2, S4→CC3 ===");
  Serial.print("# dist="); Serial.print(DIST_MIN_MM);
  Serial.print("-"); Serial.print(DIST_MAX_MM);
  Serial.print("mm  ma="); Serial.print(MA_WINDOW);
  Serial.print("  ch="); Serial.println(MIDI_CHANNEL);
  Serial.println("# cmds: 0/1/2=debug, r<ms>=print interval");

  pinMode(XSHUT_1, OUTPUT); digitalWrite(XSHUT_1, LOW);
  pinMode(XSHUT_2, OUTPUT); digitalWrite(XSHUT_2, LOW);
  pinMode(XSHUT_3, OUTPUT); digitalWrite(XSHUT_3, LOW);
  pinMode(XSHUT_4, OUTPUT); digitalWrite(XSHUT_4, LOW);
  delay(10);

  Wire.begin();
  Wire.setClock(400000);
  delay(10);
  initSensor(vl53_1, XSHUT_1, 0x30, Wire,  "S1(Wire)");
  initSensor(vl53_2, XSHUT_2, 0x31, Wire,  "S2(Wire)");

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

  // poll all sensors raw
  pollRaw(vl53_1, sr[0]);
  pollRaw(vl53_2, sr[1]);
  pollRaw(vl53_3, sr[2]);
  pollRaw(vl53_4, sr[3]);

  // update CC outputs
  updateMergedCC(cc[0], MIDI_CC_S1S3, sr[0].dist, sr[2].dist);  // CC1: S1+S3
  updateCC      (cc[1], MIDI_CC_S2,   sr[1].dist);               // CC2: S2
  updateCC      (cc[2], MIDI_CC_S4,   sr[3].dist);               // CC3: S4

  usbMIDI.read();

  if (debugLevel == 0) return;

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint < printIntervalMs) return;
  lastPrint = millis();

  if (debugLevel == 1) {
    // plotter: S1 S3 merged_smooth S2 S4
    Serial.print(sr[0].dist); Serial.print("\t");
    Serial.print(sr[2].dist); Serial.print("\t");
    Serial.print(maAvg(cc[0])); Serial.print("\t");
    Serial.print(maAvg(cc[1])); Serial.print("\t");
    Serial.println(maAvg(cc[2]));
    return;
  }

  // debug 2
  Serial.print("S1=");
  if (sr[0].dist < 0) Serial.print("---"); else { Serial.print(sr[0].dist); Serial.print("mm"); }
  Serial.print("("); Serial.print(statusStr(sr[0].vl_status)); Serial.print(")  ");

  Serial.print("S3=");
  if (sr[2].dist < 0) Serial.print("---"); else { Serial.print(sr[2].dist); Serial.print("mm"); }
  Serial.print("("); Serial.print(statusStr(sr[2].vl_status)); Serial.print(")  ");

  Serial.print("→CC1="); Serial.print(cc[0].midiLast == 255 ? 0 : cc[0].midiLast);
  Serial.print(" smooth="); Serial.print(maAvg(cc[0]));
  Serial.print("mm  ");

  Serial.print("S2=");
  if (sr[1].dist < 0) Serial.print("---"); else { Serial.print(sr[1].dist); Serial.print("mm"); }
  Serial.print("→CC2="); Serial.print(cc[1].midiLast == 255 ? 0 : cc[1].midiLast);
  Serial.print("  ");

  Serial.print("S4=");
  if (sr[3].dist < 0) Serial.print("---"); else { Serial.print(sr[3].dist); Serial.print("mm"); }
  Serial.print("→CC3="); Serial.print(cc[2].midiLast == 255 ? 0 : cc[2].midiLast);
  Serial.println();
}
