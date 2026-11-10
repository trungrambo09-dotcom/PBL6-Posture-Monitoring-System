#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ==========================================
// ESP32 + TCA9548A + 6 MPU
// CALIBRATED ACCEL + AUTO GYRO OFFSET
// ==========================================

#define SDA_PIN 21
#define SCL_PIN 22

#define TCA_ADDR 0x70
#define MPU_ADDR 0x68
#define NUM_MPU 6

#define G0 9.80665f
#define RAD_TO_DEG_F 57.2957795f

#define READ_INTERVAL 6000
#define GYRO_SAMPLES 300

struct MPUData {
  float a[3];
  float g[3];
};

// ==========================================
// SENSOR NAMES
// ==========================================

const char* names[NUM_MPU] = {
  "LUNG TREN",
  "CANH TAY TRAI",
  "CANG TAY TRAI",
  "CANH TAY PHAI",
  "CANG TAY PHAI",
  "HONG"
};

// ==========================================
// ACCEL CALIBRATION FROM YOUR DATA
// SAMPLE 53 +Z
// SAMPLE 45 -Z
// SAMPLE 47 +X
// SAMPLE 49 -X
// SAMPLE 48 +Y
// SAMPLE 72 -Y
// ==========================================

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

// ==========================================
// GYRO CALIBRATION DATA
// ==========================================

float gyroOffset[NUM_MPU][3] = {};
bool gyroOK[NUM_MPU] = {};
bool mpuReady[NUM_MPU] = {};

unsigned long sampleNumber = 0;

// ==========================================
// SELECT TCA CHANNEL
// ==========================================

bool selectTCA(uint8_t ch) {
  if (ch >= 8) return false;

  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1 << ch));

  return Wire.endTransmission() == 0;
}

// ==========================================
// WRITE REGISTER
// ==========================================

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

// ==========================================
// READ REGISTER
// ==========================================

bool readRegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(
      (uint8_t)MPU_ADDR,
      (uint8_t)1
    ) != 1)
    return false;

  value = Wire.read();
  return true;
}

// ==========================================
// INITIALIZE MPU
// ==========================================

bool initMPU(uint8_t ch) {
  if (!selectTCA(ch))
    return false;

  uint8_t id = 0;

  if (!readRegister(0x75, id))
    return false;

  Serial.printf(
    "MPU%d WHO_AM_I=0x%02X\n",
    ch + 1, id
  );

  // Keep reading even if ID differs from 0x68
  if (id != 0x68 &&
      id != 0x70 &&
      id != 0x74) {
    Serial.println(
      "WARNING: UNRECOGNIZED IMU ID"
    );
  }

  // Wake up
  if (!writeRegister(0x6B, 0x00))
    return false;

  delay(100);

  // Filter
  if (!writeRegister(0x1A, 0x04))
    return false;

  // Gyroscope +/-250 deg/s
  if (!writeRegister(0x1B, 0x00))
    return false;

  // Accelerometer +/-2g
  if (!writeRegister(0x1C, 0x00))
    return false;

  return true;
}

// ==========================================
// READ RAW SENSOR VALUES
// ==========================================

bool readMPU(uint8_t ch, MPUData &d) {
  if (!selectTCA(ch))
    return false;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(
      (uint8_t)MPU_ADDR,
      (uint8_t)14
    ) != 14)
    return false;

  uint8_t b[14];

  for (int i = 0; i < 14; i++) {
    b[i] = (uint8_t)Wire.read();
  }

  for (int axis = 0; axis < 3; axis++) {
    int p = axis * 2;

    int16_t rawA = (int16_t)(
      ((uint16_t)b[p] << 8) | b[p + 1]
    );

    p = 8 + axis * 2;

    int16_t rawG = (int16_t)(
      ((uint16_t)b[p] << 8) | b[p + 1]
    );

    d.a[axis] = rawA * (G0 / 16384.0f);
    d.g[axis] = rawG / 131.0f;
  }

  return true;
}

// ==========================================
// AUTOMATIC GYRO CALIBRATION
// ==========================================

void calibrateGyro() {
  double sum[NUM_MPU][3] = {};
  double sumSq[NUM_MPU][3] = {};
  int valid[NUM_MPU] = {};

  for (int i = 0; i < NUM_MPU; i++) {
    gyroOK[i] = false;
  }

  Serial.println();
  Serial.println("==============================");
  Serial.println(" GYROSCOPE CALIBRATION");
  Serial.println(" DO NOT MOVE THE SENSOR PLATE");
  Serial.println("==============================");

  for (int k = 0; k < GYRO_SAMPLES; k++) {
    for (int i = 0; i < NUM_MPU; i++) {
      if (!mpuReady[i])
        continue;

      MPUData d;

      if (!readMPU(i, d))
        continue;

      valid[i]++;

      for (int j = 0; j < 3; j++) {
        sum[i][j] += d.g[j];

        sumSq[i][j] +=
          (double)d.g[j] * d.g[j];
      }
    }

    delay(10);
  }

  int calibratedCount = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    Serial.printf(
      "\nMPU%d VALID=%d/%d\n",
      i + 1, valid[i], GYRO_SAMPLES
    );

    if (valid[i] < 285) {
      Serial.println("GYRO CAL FAILED: READ ERROR");
      continue;
    }

    bool stable = true;

    for (int j = 0; j < 3; j++) {
      double mean = sum[i][j] / valid[i];

      double variance =
        sumSq[i][j] / valid[i] - mean * mean;

      if (variance < 0)
        variance = 0;

      float sd = sqrtf((float)variance);

      gyroOffset[i][j] = (float)mean;

      Serial.printf(
        "GYRO %c: Offset=%+.4f SD=%.4f\n",
        'X' + j,
        gyroOffset[i][j],
        sd
      );

      if (sd > 0.80f)
        stable = false;
    }

    gyroOK[i] = stable;

    if (stable)
      calibratedCount++;

    Serial.println(
      stable ? "GYRO CAL OK" :
               "GYRO CAL UNSTABLE"
    );
  }

  Serial.printf(
    "\nGYRO CAL SUCCESS: %d/6\n",
    calibratedCount
  );
}

// ==========================================
// PRINT SENSOR DATA
// ==========================================

void printSensor(uint8_t ch, const MPUData &d) {
  float a[3];
  float g[3];

  float rawMag = sqrtf(
    d.a[0] * d.a[0] +
    d.a[1] * d.a[1] +
    d.a[2] * d.a[2]
  );

  // Apply accelerometer calibration
  for (int j = 0; j < 3; j++) {
    a[j] = (d.a[j] - accBias[ch][j])
           * accScale[ch][j];

    g[j] = d.g[j];

    if (gyroOK[ch])
      g[j] -= gyroOffset[ch][j];
  }

  float calMag = sqrtf(
    a[0] * a[0] +
    a[1] * a[1] +
    a[2] * a[2]
  );

  float error = (calMag - G0) / G0 * 100.0f;

  float roll = atan2f(
    a[1], a[2]
  ) * RAD_TO_DEG_F;

  float pitch = atan2f(
    -a[0],
    sqrtf(a[1] * a[1] + a[2] * a[2])
  ) * RAD_TO_DEG_F;

  Serial.printf(
    "\nMPU%d - %s\n",
    ch + 1, names[ch]
  );

  Serial.printf(
    "RAW ACC: Ax=%+.3f Ay=%+.3f Az=%+.3f\n",
    d.a[0], d.a[1], d.a[2]
  );

  Serial.printf(
    "CAL ACC: Ax=%+.3f Ay=%+.3f Az=%+.3f\n",
    a[0], a[1], a[2]
  );

  Serial.printf(
    "MAG RAW: %.3f m/s2\n",
    rawMag
  );

  Serial.printf(
    "MAG CAL: %.3f m/s2 | ERROR=%+.2f%%\n",
    calMag, error
  );

  Serial.printf(
    "GYRO %s: Gx=%+.3f Gy=%+.3f Gz=%+.3f\n",
    gyroOK[ch] ? "CAL" : "RAW",
    g[0], g[1], g[2]
  );

  Serial.printf(
    "ANGLE: Roll=%+.2f Pitch=%+.2f deg\n",
    roll, pitch
  );
}

// ==========================================
// SETUP
// ==========================================

void setup() {
  Serial.begin(115200);
  delay(1500);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(50);

  Serial.println();
  Serial.println("==============================");
  Serial.println(" 6 MPU - CALIBRATED READING");
  Serial.println("==============================");

  int initialized = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    for (int attempt = 0; attempt < 3; attempt++) {
      if (initMPU(i)) {
        mpuReady[i] = true;
        initialized++;
        break;
      }

      delay(200);
    }

    Serial.printf(
      "MPU%d: %s\n",
      i + 1,
      mpuReady[i] ? "INIT OK" : "INIT ERROR"
    );
  }

  Serial.printf(
    "\nINITIALIZED: %d/6\n",
    initialized
  );

  Serial.println();
  Serial.println("KEEP ALL MPUS STILL");
  Serial.println("GYRO CAL STARTS IN 5 SECONDS");

  delay(5000);

  calibrateGyro();

  Serial.println();
  Serial.println("COMMAND: g = RECALIBRATE GYRO");
}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {
  while (Serial.available()) {
    char cmd = (char)Serial.read();

    if (cmd == 'g') {
      calibrateGyro();
    }
  }

  sampleNumber++;

  Serial.println();
  Serial.println("================================");

  Serial.printf(
    "SAMPLE NUMBER: %lu\n",
    sampleNumber
  );

  Serial.println("================================");

  int countOK = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    if (!mpuReady[i]) {
      mpuReady[i] = initMPU(i);

      if (mpuReady[i]) {
        gyroOK[i] = false;
      }
    }

    if (!mpuReady[i]) {
      Serial.printf(
        "MPU%d: INITIALIZATION FAILED\n",
        i + 1
      );
      continue;
    }

    MPUData d;

    if (readMPU(i, d)) {
      printSensor(i, d);
      countOK++;
    } else {
      Serial.printf(
        "MPU%d: READ FAILED\n",
        i + 1
      );

      mpuReady[i] = false;
      gyroOK[i] = false;
    }
  }

  Serial.printf(
    "\nREAD SUCCESS: %d/6\n",
    countOK
  );

  Serial.println(
    "NEXT READ AFTER 6 SECONDS"
  );

  delay(READ_INTERVAL);
}
