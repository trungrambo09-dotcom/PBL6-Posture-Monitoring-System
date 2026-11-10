#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define TCA_ADDR 0x70
#define MPU_ADDR 0x68
#define NUM_MPU 6

#define G0 9.80665f
#define RAD2DEG 57.2957795f
#define GYRO_SAMPLES 300
#define TEST_SAMPLES 50

// ========================================
// HE SO HIEU CHUAN DA KIEM TRA
// ========================================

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

const char* names[NUM_MPU] = {
  "LUNG TREN",
  "CANH TAY TRAI",
  "CANG TAY TRAI",
  "CANH TAY PHAI",
  "CANG TAY PHAI",
  "HONG"
};

const float references[5] = {
  -30.0f, 0.0f, 20.0f, 60.0f, 90.0f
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

// Doi dau neu nghieng ve phia truoc
// nhung chuong trinh hien goc am
int angleSign = 1;

unsigned long lastLive = 0;

// ========================================
// I2C FUNCTIONS
// ========================================

bool selectTCA(uint8_t ch) {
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

// ========================================
// INITIALIZE
// ========================================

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

  // Keep the ID handling used previously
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

// ========================================
// READ RAW MPU DATA
// ========================================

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

  for (int k = 0; k < 14; k++)
    b[k] = (uint8_t)Wire.read();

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

// ========================================
// GYROSCOPE CALIBRATION
// ========================================

void calibrateGyro() {
  double sum[NUM_MPU][3] = {};
  double sumSq[NUM_MPU][3] = {};
  int valid[NUM_MPU] = {};

  for (int i = 0; i < NUM_MPU; i++)
    gyroReady[i] = false;

  Serial.println();
  Serial.println("GYRO CALIBRATION");
  Serial.println("KEEP ALL MPU STILL");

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

  int passed = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    if (valid[i] < 285) {
      Serial.printf(
        "MPU%d GYRO READ ERROR\n", i + 1
      );
      continue;
    }

    bool stable = true;

    for (int j = 0; j < 3; j++) {
      double mean = sum[i][j] / valid[i];

      double variance =
        sumSq[i][j] / valid[i] -
        mean * mean;

      if (variance < 0)
        variance = 0;

      float sd = sqrtf((float)variance);

      gyroOffset[i][j] = (float)mean;

      if (sd > 0.80f)
        stable = false;
    }

    gyroReady[i] = stable;

    if (stable) passed++;

    Serial.printf(
      "MPU%d GYRO: %s\n",
      i + 1,
      stable ? "CAL OK" : "UNSTABLE"
    );
  }

  Serial.printf(
    "GYRO CAL SUCCESS: %d/6\n", passed
  );
}

// ========================================
// CALCULATED TILT ANGLE
// ========================================

// Rotation around sensor Y axis.
// Suitable for static pitch-angle test
// within the specified -30 to +90 range.

float getTilt(uint8_t ch, const MPUData &d) {
  float ax =
    (d.a[0] - accBias[ch][0])
    * accScale[ch][0];

  float az =
    (d.a[2] - accBias[ch][2])
    * accScale[ch][2];

  return atan2f(-ax, az) * RAD2DEG;
}

// ========================================
// MEASURE 50 SAMPLES FOR ALL MPUS
// ========================================

bool measureAngles(
  float average[NUM_MPU],
  float sd[NUM_MPU]
) {
  double sum[NUM_MPU] = {};
  double sumSq[NUM_MPU] = {};

  for (int k = 0; k < TEST_SAMPLES; k++) {
    for (int i = 0; i < NUM_MPU; i++) {
      if (!ready[i]) {
        Serial.printf(
          "MPU%d NOT READY\n", i + 1
        );
        return false;
      }

      MPUData d;

      if (!readMPU(i, d)) {
        Serial.printf(
          "MPU%d READ ERROR\n", i + 1
        );
        return false;
      }

      float tilt = getTilt(i, d);

      sum[i] += tilt;
      sumSq[i] +=
        (double)tilt * tilt;
    }

    delay(40);
  }

  for (int i = 0; i < NUM_MPU; i++) {
    double mean = sum[i] / TEST_SAMPLES;

    double variance =
      sumSq[i] / TEST_SAMPLES -
      mean * mean;

    if (variance < 0)
      variance = 0;

    average[i] = (float)mean;
    sd[i] = sqrtf((float)variance);
  }

  return true;
}

// ========================================
// SET ZERO REFERENCE
// ========================================

void setZero() {
  float mean[NUM_MPU], sd[NUM_MPU];

  Serial.println();
  Serial.println("SETTING ZERO REFERENCE");
  Serial.println("KEEP THE PLATE AT 0 DEGREES");

  if (!measureAngles(mean, sd)) {
    Serial.println("ZERO CAL FAILED");
    return;
  }

  for (int i = 0; i < NUM_MPU; i++) {
    if (sd[i] > 1.0f) {
      Serial.printf(
        "MPU%d UNSTABLE SD=%.2f\n",
        i + 1, sd[i]
      );
      Serial.println("ZERO NOT SAVED");
      return;
    }
  }

  for (int i = 0; i < NUM_MPU; i++)
    zeroAngle[i] = mean[i];

  zeroReady = true;

  Serial.println();
  Serial.println("ZERO REFERENCE SAVED");

  for (int i = 0; i < NUM_MPU; i++) {
    Serial.printf(
      "MPU%d ZERO OFFSET=%+.3f deg\n",
      i + 1, zeroAngle[i]
    );
  }

  Serial.println(
    "NOW ALL RELATIVE ANGLES START AT 0"
  );
}

// ========================================
// TEST KNOWN ANGLE
// ========================================

void runAngleTest(int step) {
  if (!zeroReady) {
    Serial.println("SEND z TO SET ZERO FIRST");
    return;
  }

  float expected = references[step];

  Serial.println();
  Serial.println("================================");

  Serial.printf(
    "PM-IT-05 STEP %d\n", step + 1
  );

  Serial.printf(
    "REFERENCE ANGLE: %+.1f deg\n",
    expected
  );

  Serial.println("MEASURING 50 SAMPLES...");

  float mean[NUM_MPU], sd[NUM_MPU];

  if (!measureAngles(mean, sd)) {
    Serial.println("TEST FAILED: READ ERROR");
    return;
  }

  int countPass = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    float measured =
      angleSign * (mean[i] - zeroAngle[i]);

    float error = measured - expected;

    bool pass =
      fabsf(error) <= 5.0f &&
      sd[i] <= 1.0f;

    if (pass) countPass++;

    Serial.printf(
      "MPU%d: ANGLE=%+.2f ERROR=%+.2f "
      "SD=%.2f %s\n",
      i + 1,
      measured,
      error,
      sd[i],
      pass ? "PASS" : "FAIL"
    );
  }

  Serial.println();

  Serial.printf(
    "ALL SENSOR RESULTS: %d/6 PASS\n",
    countPass
  );

  Serial.println(
    "PRIMARY TEST SENSOR: MPU1"
  );

  Serial.println("================================");
}

// ========================================
// LIVE MPU1 DATA
// ========================================

void printLive() {
  if (!zeroReady)
    return;

  MPUData d;

  if (!readMPU(0, d))
    return;

  float angle =
    angleSign * (getTilt(0, d) - zeroAngle[0]);

  float ax =
    (d.a[0] - accBias[0][0])
    * accScale[0][0];

  float ay =
    (d.a[1] - accBias[0][1])
    * accScale[0][1];

  float az =
    (d.a[2] - accBias[0][2])
    * accScale[0][2];

  float mag = sqrtf(
    ax * ax + ay * ay + az * az
  );

  Serial.printf(
    "LIVE MPU1: ANGLE=%+.2f deg "
    "| MAG=%.3f m/s2\n",
    angle, mag
  );
}

// ========================================
// MENU
// ========================================

void showMenu() {
  Serial.println();
  Serial.println("======== PM-IT-05 =========");
  Serial.println("z = SET 0 DEG REFERENCE");
  Serial.println("s = REVERSE ANGLE SIGN");
  Serial.println("1 = TEST -30 DEG");
  Serial.println("2 = TEST   0 DEG");
  Serial.println("3 = TEST +20 DEG");
  Serial.println("4 = TEST +60 DEG");
  Serial.println("5 = TEST +90 DEG");
  Serial.println("g = RECALIBRATE GYRO");
  Serial.println("h = SHOW MENU");
  Serial.println("===========================");
}

// ========================================
// SETUP
// ========================================

void setup() {
  Serial.begin(115200);
  delay(1500);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(100);

  Serial.println();
  Serial.println("PBL6 PM-IT-05 ANGLE TEST");

  int success = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    for (int attempt = 0; attempt < 3; attempt++) {
      if (initMPU(i)) {
        ready[i] = true;
        success++;
        break;
      }
      delay(200);
    }

    Serial.printf(
      "MPU%d INIT: %s\n",
      i + 1,
      ready[i] ? "OK" : "ERROR"
    );
  }

  Serial.printf(
    "\nINITIALIZED: %d/6\n", success
  );

  Serial.println("KEEP PLATE STILL");
  delay(5000);

  calibrateGyro();
  showMenu();
}

// ========================================
// LOOP
// ========================================

void loop() {
  while (Serial.available()) {
    char c = (char)Serial.read();

    if (c == 'z') {
      setZero();
    }
    else if (c == 's') {
      angleSign = -angleSign;

      Serial.printf(
        "ANGLE SIGN=%d\n", angleSign
      );
    }
    else if (c >= '1' && c <= '5') {
      runAngleTest(c - '1');
    }
    else if (c == 'g') {
      calibrateGyro();
    }
    else if (c == 'h') {
      showMenu();
    }
  }

  if (millis() - lastLive >= 1000) {
    lastLive = millis();
    printLive();
  }

  delay(10);
}
