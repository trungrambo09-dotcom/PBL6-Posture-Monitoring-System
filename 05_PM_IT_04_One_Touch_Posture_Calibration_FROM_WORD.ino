#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define BUTTON_PIN 27

#define TCA_ADDR 0x70
#define MPU_ADDR 0x68
#define NUM_MPU 6

#define G0 9.80665f
#define RAD2DEG 57.2957795f

#define GYRO_SAMPLES 300
#define ZERO_SAMPLES 50

const char* names[NUM_MPU] = {
  "LUNG TREN",
  "CANH TAY TRAI",
  "CANG TAY TRAI",
  "CANH TAY PHAI",
  "CANG TAY PHAI",
  "HONG"
};

// =====================================
// EXISTING ACCEL CALIBRATION
// DO NOT CHANGE
// =====================================

const float accBias[NUM_MPU][3] = {
  {-0.2955f, -0.0615f, -1.6320f},
  {+0.1255f, -0.0955f, +0.4560f},
  {+0.0130f, -0.0060f, -0.2420f},
  {+0.5360f, -0.1040f, +0.5870f},
  {+0.2950f, -0.1925f, +0.3830f},
  {+0.0275f, -0.1150f, +0.3760f}
};

const float accScale[NUM_MPU][3] = {
  {1.001854f, 1.000117f, 0.987578f},
  {0.996965f, 1.000730f, 0.978415f},
  {0.999149f, 0.998437f, 0.986485f},
  {0.999557f, 0.994690f, 0.974622f},
  {0.996408f, 1.005140f, 0.974042f},
  {1.003289f, 1.000474f, 0.982237f}
};

struct MPUData {
  float a[3];
  float g[3];
};

bool ready[NUM_MPU] = {};
bool gyroReady[NUM_MPU] = {};

float gyroOffset[NUM_MPU][3] = {};
float zeroAngle[NUM_MPU] = {};

bool zeroReady = false;
bool nvsReady = false;

Preferences prefs;

bool buttonStable = HIGH;
bool buttonLastRaw = HIGH;

unsigned long buttonChangeMs = 0;
unsigned long lastPrintMs = 0;

// =====================================
// I2C FUNCTIONS
// =====================================

bool selectTCA(uint8_t ch) {
  if (ch >= 8) return false;

  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1U << ch));
  return Wire.endTransmission() == 0;
}

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readReg(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(
      (uint8_t)MPU_ADDR,
      (uint8_t)1) != 1)
    return false;

  value = Wire.read();
  return true;
}

// =====================================
// INITIALIZE MPU
// =====================================

bool initMPU(uint8_t ch) {
  if (!selectTCA(ch))
    return false;

  uint8_t id = 0;

  if (!readReg(0x75, id))
    return false;

  Serial.printf(
    "MPU%d WHO_AM_I=0x%02X\n",
    ch + 1, id
  );

  if (id != 0x68 &&
      id != 0x70 &&
      id != 0x74) {
    Serial.println("WARNING: UNKNOWN IMU ID");
  }

  if (!writeReg(0x6B, 0x00))
    return false;

  delay(100);

  if (!writeReg(0x1A, 0x04))
    return false;

  if (!writeReg(0x1B, 0x00))
    return false;

  if (!writeReg(0x1C, 0x00))
    return false;

  return true;
}

// =====================================
// READ MPU
// =====================================

bool readMPU(uint8_t ch, MPUData &d) {
  if (!selectTCA(ch))
    return false;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(
      (uint8_t)MPU_ADDR,
      (uint8_t)14) != 14)
    return false;

  uint8_t b[14];

  for (int k = 0; k < 14; k++) {
    b[k] = (uint8_t)Wire.read();
  }

  for (int j = 0; j < 3; j++) {
    int p = j * 2;

    int16_t rawA = (int16_t)(
      ((uint16_t)b[p] << 8) | b[p + 1]
    );

    p = 8 + j * 2;

    int16_t rawG = (int16_t)(
      ((uint16_t)b[p] << 8) | b[p + 1]
    );

    d.a[j] = rawA * (G0 / 16384.0f);
    d.g[j] = rawG / 131.0f;
  }

  return true;
}

// =====================================
// CORRECTED PITCH ANGLE
// =====================================

float getAngle(uint8_t ch, const MPUData &d) {
  float ax =
    (d.a[0] - accBias[ch][0])
    * accScale[ch][0];

  float az =
    (d.a[2] - accBias[ch][2])
    * accScale[ch][2];

  return atan2f(-ax, az) * RAD2DEG;
}

// Angle difference with wrap protection
float angleDifference(float current, float ref) {
  float diff = current - ref;

  while (diff > 180.0f) diff -= 360.0f;
  while (diff < -180.0f) diff += 360.0f;

  return diff;
}

// =====================================
// GYROSCOPE OFFSET CALIBRATION
// =====================================

void calibrateGyro() {
  double sum[NUM_MPU][3] = {};
  double sumSq[NUM_MPU][3] = {};
  int valid[NUM_MPU] = {};

  Serial.println();
  Serial.println("GYROSCOPE CALIBRATION");
  Serial.println("DO NOT MOVE THE PLATE");

  for (int i = 0; i < NUM_MPU; i++)
    gyroReady[i] = false;

  for (int k = 0; k < GYRO_SAMPLES; k++) {
    for (int i = 0; i < NUM_MPU; i++) {
      if (!ready[i]) continue;

      MPUData d;

      if (!readMPU(i, d)) continue;

      valid[i]++;

      for (int j = 0; j < 3; j++) {
        sum[i][j] += d.g[j];

        sumSq[i][j] +=
          (double)d.g[j] * d.g[j];
      }
    }

    delay(10);
  }

  int pass = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    if (valid[i] < 285) {
      Serial.printf(
        "MPU%d GYRO READ ERROR\n",
        i + 1
      );
      continue;
    }

    bool stable = true;

    for (int j = 0; j < 3; j++) {
      double mean = sum[i][j] / valid[i];

      double var =
        sumSq[i][j] / valid[i] -
        mean * mean;

      if (var < 0) var = 0;

      gyroOffset[i][j] = (float)mean;

      if (sqrtf((float)var) > 0.8f)
        stable = false;
    }

    gyroReady[i] = stable;

    if (stable) pass++;

    Serial.printf(
      "MPU%d GYRO: %s\n",
      i + 1,
      stable ? "CAL OK" : "UNSTABLE"
    );
  }

  Serial.printf(
    "GYRO CAL SUCCESS: %d/6\n", pass
  );
}

// =====================================
// BUTTON POSTURE CALIBRATION
// =====================================

void calibratePosture() {
  unsigned long start = millis();

  double sum[NUM_MPU] = {};
  double sumSq[NUM_MPU] = {};
  float newZero[NUM_MPU] = {};

  Serial.println();
  Serial.println("==============================");
  Serial.println("BUTTON PRESSED");
  Serial.println("POSTURE CALIBRATION START");
  Serial.println("KEEP THE PLATE STILL");

  // Read 50 samples of all 6 sensors.
  for (int k = 0; k < ZERO_SAMPLES; k++) {
    for (int i = 0; i < NUM_MPU; i++) {
      if (!ready[i]) {
        Serial.printf("MPU%d NOT READY\n", i+1);
        return;
      }

      MPUData d;

      if (!readMPU(i, d)) {
        Serial.printf(
          "MPU%d READ ERROR\n", i+1
        );
        return;
      }

      float angle = getAngle(i, d);

      sum[i] += angle;
      sumSq[i] +=
        (double)angle * angle;
    }

    delay(10);
  }

  bool stable = true;

  for (int i = 0; i < NUM_MPU; i++) {
    double mean = sum[i] / ZERO_SAMPLES;

    double var =
      sumSq[i] / ZERO_SAMPLES -
      mean * mean;

    if (var < 0) var = 0;

    float sd = sqrtf((float)var);

    newZero[i] = (float)mean;

    Serial.printf(
      "MPU%d ZERO=%+.2f SD=%.2f\n",
      i + 1, newZero[i], sd
    );

    if (sd > 1.0f) {
      stable = false;
      Serial.printf(
        "MPU%d UNSTABLE\n", i+1
      );
    }
  }

  if (!stable) {
    Serial.println("ZERO CAL FAILED - UNSTABLE");
    return;
  }

  // Store in RAM and NVS
  for (int i = 0; i < NUM_MPU; i++)
    zeroAngle[i] = newZero[i];

  zeroReady = true;

  bool saved = false;

  if (nvsReady) {
    // Mark invalid before overwriting NVS
    prefs.putBool("valid", false);

    saved = prefs.putBytes(
      "zero",
      zeroAngle,
      sizeof(zeroAngle)
    ) == sizeof(zeroAngle);

    if (saved)
      saved = prefs.putBool("valid", true);
  }

  unsigned long elapsed = millis() - start;

  Serial.println();
  Serial.printf(
    "CALIBRATION TIME: %lu ms\n",
    elapsed
  );

  Serial.printf(
    "TIME REQUIREMENT <= 2000 ms: %s\n",
    elapsed <= 2000 ? "PASS" : "FAIL"
  );

  Serial.printf(
    "NVS SAVE: %s\n",
    saved ? "OK" : "FAILED"
  );

  Serial.println(
    "POSTURE ZERO CALIBRATION COMPLETE"
  );

  Serial.println("==============================");
}

// =====================================
// LOAD SAVED POSTURE
// =====================================

void loadPostureZero() {
  if (!nvsReady)
    return;

  if (!prefs.getBool("valid", false))
    return;

  if (prefs.getBytesLength("zero")
      != sizeof(zeroAngle))
    return;

  float loaded[NUM_MPU] = {};

  if (prefs.getBytes(
      "zero", loaded, sizeof(loaded)
    ) != sizeof(loaded))
    return;

  for (int i = 0; i < NUM_MPU; i++) {
    if (!isfinite(loaded[i]) ||
        fabsf(loaded[i]) > 180.0f)
      return;
  }

  for (int i = 0; i < NUM_MPU; i++)
    zeroAngle[i] = loaded[i];

  zeroReady = true;

  Serial.println(
    "SAVED ZERO REFERENCE RESTORED"
  );
}

// =====================================
// CHECK BUTTON - DEBOUNCE
// =====================================

void checkButton() {
  bool raw = digitalRead(BUTTON_PIN);

  if (raw != buttonLastRaw) {
    buttonChangeMs = millis();
    buttonLastRaw = raw;
  }

  if ((millis() - buttonChangeMs >= 30)
      && raw != buttonStable) {

    buttonStable = raw;

    if (buttonStable == LOW) {
      calibratePosture();
    }
  }
}

// =====================================
// PRINT LIVE ANGLES
// =====================================

void printAngles() {
  Serial.println();
  Serial.println("===== POSTURE ANGLES =====");

  if (!zeroReady) {
    Serial.println(
      "PRESS BUTTON TO SET ZERO"
    );
    return;
  }

  int countOK = 0;
  int countPass = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    MPUData d;

    if (!ready[i] || !readMPU(i, d)) {
      Serial.printf("MPU%d READ ERROR\n", i+1);
      continue;
    }

    countOK++;

    float relative = angleDifference(
      getAngle(i, d), zeroAngle[i]
    );

    if (fabsf(relative) <= 2.0f)
      countPass++;

    Serial.printf(
      "MPU%d: RELATIVE=%+.2f deg %s\n",
      i + 1,
      relative,
      fabsf(relative) <= 2.0f
        ? "WITHIN 2 DEG"
        : "OUTSIDE 2 DEG"
    );
  }

  Serial.printf(
    "READ SUCCESS: %d/6\n",
    countOK
  );

  Serial.printf(
    "WITHIN ZERO TOLERANCE: %d/6\n",
    countPass
  );
}

// =====================================
// SETUP
// =====================================

void setup() {
  Serial.begin(115200);
  delay(1500);

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  buttonStable = digitalRead(BUTTON_PIN);
  buttonLastRaw = buttonStable;

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(100);

  Serial.println();
  Serial.println("==============================");
  Serial.println("PBL6 - PM-IT-04");
  Serial.println("ONE BUTTON POSTURE CALIBRATION");
  Serial.println("==============================");

  int initialized = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    for (int attempt = 0; attempt < 3; attempt++) {
      if (initMPU(i)) {
        ready[i] = true;
        initialized++;
        break;
      }
      delay(200);
    }

    Serial.printf(
      "MPU%d INIT: %s\n",
      i+1,
      ready[i] ? "OK" : "ERROR"
    );
  }

  Serial.printf(
    "INITIALIZED: %d/6\n",
    initialized
  );

  nvsReady = prefs.begin(
    "pbl6posture", false
  );

  loadPostureZero();

  Serial.println(
    "KEEP PLATE STILL FOR GYRO CAL"
  );

  delay(5000);
  calibrateGyro();

  Serial.println();
  Serial.println("READY");
  Serial.println("PRESS GPIO27 BUTTON TO SET ZERO");
  Serial.println("SERIAL COMMAND: p = PRINT ANGLES");
}

// =====================================
// LOOP
// =====================================

void loop() {
  checkButton();

  while (Serial.available()) {
    char cmd = (char)Serial.read();

    if (cmd == 'p')
      printAngles();
  }

  if (millis() - lastPrintMs >= 1000) {
    lastPrintMs = millis();
    printAngles();
  }

  delay(5);
}
