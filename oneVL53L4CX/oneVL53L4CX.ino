// Single L4CX (S5) - nearest valid + persistence-based outlier handling
// Prints all objects each frame + selection logic.
//
// Outlier strategy:
//   - If new sample within OUTLIER_MM of avg: accept normally
//   - If outside: don't push to avg, but track in "candidate" buffer
//   - If we see ACCEPT_AFTER outliers in a row that agree (within OUTLIER_MM
//     of each other), flush the avg buffer and accept them as new truth

#include <Wire.h>
#include <vl53l4cx_class.h>

#define LED_PIN  13
#define XSHUT_PIN 20

const uint32_t TIMING_BUDGET_US = 30000;
const int      AVG_WINDOW       = 8;
const int16_t  MIN_DISTANCE_MM  = 50;
const int16_t  MAX_DISTANCE_MM  = 4000;
const int16_t  OUTLIER_MM       = 400;
const int      ACCEPT_AFTER     = 3;   // consecutive outliers needed to accept

VL53L4CX sensor(&Wire, -1);

int16_t  buf[AVG_WINDOW];
uint8_t  bufCount = 0;
uint8_t  bufIdx   = 0;

// outlier persistence tracking
int16_t  candidateLast = -1;
int      candidateCount = 0;

void haltBlink() {
  while (1) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }
}

void pushSample(int16_t v) {
  buf[bufIdx] = v;
  bufIdx = (bufIdx + 1) % AVG_WINDOW;
  if (bufCount < AVG_WINDOW) bufCount++;
}

void resetBuf(int16_t seed) {
  buf[0] = seed;
  bufIdx = 1 % AVG_WINDOW;
  bufCount = 1;
}

int16_t avg() {
  if (bufCount == 0) return -1;
  int32_t sum = 0;
  for (int i = 0; i < bufCount; i++) sum += buf[i];
  return sum / bufCount;
}

void setup() {
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}
  Serial.println("# === S5 filtered + persistence ===");
  Serial.print("# min="); Serial.print(MIN_DISTANCE_MM);
  Serial.print("  outlier="); Serial.print(OUTLIER_MM);
  Serial.print("  accept_after="); Serial.print(ACCEPT_AFTER);
  Serial.print("  avg_window="); Serial.println(AVG_WINDOW);

  // pinMode(XSHUT_PIN, OUTPUT);
  // digitalWrite(XSHUT_PIN, LOW);
  // delay(10);

  Wire.begin();  Wire.setClock(400000);
  delay(10);

  digitalWrite(XSHUT_PIN, HIGH);
  delay(100);
  sensor.begin();
  delay(10);
  int status = sensor.InitSensor(0x29 << 1);
  if (status != 0) {
    Serial.print("# init failed: "); Serial.println(status);
    haltBlink();
  }
  sensor.VL53L4CX_SetDistanceMode(VL53L4CX_DISTANCEMODE_LONG);
  sensor.VL53L4CX_SetMeasurementTimingBudgetMicroSeconds(TIMING_BUDGET_US);
  sensor.VL53L4CX_StartMeasurement();
  Serial.println("# init OK, ranging");
  digitalWrite(LED_PIN, HIGH);
}

void loop() {
  uint8_t ready = 0;
  sensor.VL53L4CX_GetMeasurementDataReady(&ready);
  if (!ready) return;

  VL53L4CX_MultiRangingData_t data;
  sensor.VL53L4CX_GetMultiRangingData(&data);
  sensor.VL53L4CX_ClearInterruptAndStartMeasurement();

  // print all objects with distance, status, signal
  Serial.print("objs="); Serial.print(data.NumberOfObjectsFound); Serial.print(" [");
  for (int j = 0; j < data.NumberOfObjectsFound; j++) {
    if (j > 0) Serial.print(", ");
    Serial.print("d="); Serial.print(data.RangeData[j].RangeMilliMeter);
    Serial.print(" st="); Serial.print(data.RangeData[j].RangeStatus);
    Serial.print(" sig="); Serial.print(data.RangeData[j].SignalRateRtnMegaCps / 65536.0, 2);
  }
  Serial.print("]  ");

  // pick nearest valid object passing min/max
  int16_t bestDist = -1;
  for (int j = 0; j < data.NumberOfObjectsFound; j++) {
    int16_t d  = data.RangeData[j].RangeMilliMeter;
    uint8_t st = data.RangeData[j].RangeStatus;
    if (st != 0 && st != 6) continue;
    if (d < MIN_DISTANCE_MM || d > MAX_DISTANCE_MM) continue;
    if (bestDist == -1 || d < bestDist) bestDist = d;
  }

  // outlier handling with persistence
  int16_t currentAvg = avg();
  const char* tag = "";

  if (bestDist <= 0) {
    tag = "no-target";
    // don't reset candidate; missing reading isn't evidence of new truth
  } else if (currentAvg <= 0) {
    // first sample - just accept
    pushSample(bestDist);
    tag = "init";
  } else if (abs(bestDist - currentAvg) <= OUTLIER_MM) {
    // in-range: normal accept, reset outlier streak
    pushSample(bestDist);
    candidateCount = 0;
    candidateLast = -1;
    tag = "ok";
  } else {
    // outlier: check if it agrees with prior outliers
    if (candidateLast > 0 && abs(bestDist - candidateLast) <= OUTLIER_MM) {
      candidateCount++;
    } else {
      candidateCount = 1;
    }
    candidateLast = bestDist;

    if (candidateCount >= ACCEPT_AFTER) {
      // pattern is consistent - accept as new truth
      resetBuf(bestDist);
      candidateCount = 0;
      candidateLast = -1;
      tag = "RESET";
    } else {
      tag = "outlier";
    }
  }

  int16_t smoothed = avg();

  Serial.print("raw=");
  if (bestDist < 0) Serial.print("---");
  else              Serial.print(bestDist);
  Serial.print("  smooth=");
  if (smoothed < 0) Serial.print("---");
  else              Serial.print(smoothed);
  Serial.print("  ["); Serial.print(tag);
  if (candidateCount > 0) { Serial.print(" "); Serial.print(candidateCount); Serial.print("/"); Serial.print(ACCEPT_AFTER); }
  Serial.println("]");
}
