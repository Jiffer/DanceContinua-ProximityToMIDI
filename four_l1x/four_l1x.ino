#include <Wire.h>
#include "Adafruit_VL53L1X.h"

#define XSHUT_1  2
#define XSHUT_2  3
#define XSHUT_3  4
#define XSHUT_4  5
#define IRQ_PIN  -1
#define LED_PIN  13

Adafruit_VL53L1X vl53_1 = Adafruit_VL53L1X(XSHUT_1, IRQ_PIN);
Adafruit_VL53L1X vl53_2 = Adafruit_VL53L1X(XSHUT_2, IRQ_PIN);
Adafruit_VL53L1X vl53_3 = Adafruit_VL53L1X(XSHUT_3, IRQ_PIN);
Adafruit_VL53L1X vl53_4 = Adafruit_VL53L1X(XSHUT_4, IRQ_PIN);

const char* statusStr(uint8_t s) {
  switch (s) {
    case 0:  return "OK";
    case 1:  return "SIGMA";
    case 2:  return "SIG_FAIL";
    case 4:  return "OOB";
    case 5:  return "HW_FAIL";
    case 7:  return "WRAP";
    case 8:  return "PROC_FAIL";
    case 14: return "INVALID";
    default: return "UNK";
  }
}

void haltBlink() {
  while (1) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
}

void scanBus(const char* label) {
  Serial.print("# bus ["); Serial.print(label); Serial.print("]: ");
  bool found = false;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print("0x"); Serial.print(a, HEX); Serial.print(" ");
      found = true;
    }
  }
  if (!found) Serial.print("(nothing)");
  Serial.println();
}

void initSensor(Adafruit_VL53L1X &sensor, uint8_t xshut,
                uint8_t addr, const char* name) {
  digitalWrite(xshut, HIGH);
  delay(10);
  if (!sensor.begin(0x29, &Wire)) {
    Serial.print("# "); Serial.print(name);
    Serial.print(" init failed: "); Serial.println(sensor.vl_status);
    haltBlink();
  }
  if (addr != 0x29) {
    sensor.VL53L1X_SetI2CAddress(addr << 1);  // library expects 8-bit form
    delay(100);
  }
  scanBus(name);
  sensor.startRanging();
  sensor.setTimingBudget(33);
  Serial.print("# "); Serial.print(name);
  Serial.print(" OK at 0x"); Serial.println(addr, HEX);
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}
  Serial.println("# === Four L1X sensors ===");

  pinMode(XSHUT_1, OUTPUT); digitalWrite(XSHUT_1, LOW);
  pinMode(XSHUT_2, OUTPUT); digitalWrite(XSHUT_2, LOW);
  pinMode(XSHUT_3, OUTPUT); digitalWrite(XSHUT_3, LOW);
  pinMode(XSHUT_4, OUTPUT); digitalWrite(XSHUT_4, LOW);
  delay(10);

  Wire.begin();
  Wire.setClock(400000);
  delay(10);

  scanBus("before any init");

  initSensor(vl53_1, XSHUT_1, 0x30, "S1");
  initSensor(vl53_2, XSHUT_2, 0x31, "S2");
  initSensor(vl53_3, XSHUT_3, 0x32, "S3");
  initSensor(vl53_4, XSHUT_4, 0x29, "S4");  // last stays at default

  scanBus("final");
  Serial.println("# ranging started");
  digitalWrite(LED_PIN, HIGH);
}

void loop() {
  if (!vl53_1.dataReady()) return;
  if (!vl53_2.dataReady()) return;
  if (!vl53_3.dataReady()) return;
  if (!vl53_4.dataReady()) return;

  int16_t d1 = vl53_1.distance(); vl53_1.clearInterrupt();
  int16_t d2 = vl53_2.distance(); vl53_2.clearInterrupt();
  int16_t d3 = vl53_3.distance(); vl53_3.clearInterrupt();
  int16_t d4 = vl53_4.distance(); vl53_4.clearInterrupt();

  Serial.print("S1: ");
  if (d1 < 0) Serial.print("---"); else { Serial.print(d1); Serial.print("mm"); }
  Serial.print(" ("); Serial.print(statusStr(vl53_1.vl_status)); Serial.print(")  ");

  Serial.print("S2: ");
  if (d2 < 0) Serial.print("---"); else { Serial.print(d2); Serial.print("mm"); }
  Serial.print(" ("); Serial.print(statusStr(vl53_2.vl_status)); Serial.print(")  ");

  Serial.print("S3: ");
  if (d3 < 0) Serial.print("---"); else { Serial.print(d3); Serial.print("mm"); }
  Serial.print(" ("); Serial.print(statusStr(vl53_3.vl_status)); Serial.print(")  ");

  Serial.print("S4: ");
  if (d4 < 0) Serial.print("---"); else { Serial.print(d4); Serial.print("mm"); }
  Serial.print(" ("); Serial.print(statusStr(vl53_4.vl_status)); Serial.println(")");
}
