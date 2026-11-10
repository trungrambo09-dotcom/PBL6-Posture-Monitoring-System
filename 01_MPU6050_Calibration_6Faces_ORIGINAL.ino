#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ESP32 DevKit V1 + TCA9548A + six MPU6050 sensors
// Interactive accelerometer 6-position calibration, one MPU at a time.
// Serial Monitor: 115200 baud. Send 1..6 to select sensor, s to sample,
// r to preview axes, v to validate current orientation after calibration.

#define SDA_PIN 21
#define SCL_PIN 22
#define TCA_ADDR 0x70
#define MPU_ADDR 0x68
#define SENSOR_COUNT 6
#define N_SAMPLES 200
#define G_MPS2 9.80665f

struct AccStats {
  int valid;
  int failed;
  float mean[3];
  float meanMagnitude;
  float sdMagnitude;
};

bool selectChannel(uint8_t channel);
bool writeRegister(uint8_t reg, uint8_t value);
bool readRegister(uint8_t reg, uint8_t &value);
bool initSensor(uint8_t channel);
bool readAcceleration(float a[3]);
AccStats measure(uint8_t channel, int samples);
void printPrompt();
void storeFace();
void verifyCalibrated();

const char* sensorNames[SENSOR_COUNT] = {
  "LUNG TREN", "CANH TAY TRAI TREN", "CANG TAY TRAI",
  "CANH TAY PHAI TREN", "CANG TAY PHAI", "HONG"
};

const char* faceNames[6] = {"+Z", "-Z", "+X", "-X", "+Y", "-Y"};
const uint8_t faceAxis[6] = {2, 2, 0, 0, 1, 1};
const int8_t faceSign[6] = {1, -1, 1, -1, 1, -1};

bool sensorReady[SENSOR_COUNT] = {false};
bool accelCalibrated[SENSOR_COUNT] = {false};
float faces[SENSOR_COUNT][6][3] = {{{0}}};
float accelBias[SENSOR_COUNT][3] = {{0}};
float accelScale[SENSOR_COUNT][3] = {{1,1,1},{1,1,1},{1,1,1},
                                     {1,1,1},{1,1,1},{1,1,1}};
int selectedSensor = -1;
int nextFace = 0;

bool selectChannel(uint8_t channel) {
  if (channel >= 8) return false;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1U << channel));
  return Wire.endTransmission() == 0;
}

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegister(uint8_t reg, uint8_t &value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) return false;
  value = Wire.read();
  return true;
}

bool initSensor(uint8_t channel) {
  if (!selectChannel(channel)) return false;
  if (!writeRegister(0x6B, 0x01)) return false;  // wake, PLL X gyro clock
  delay(80);
  if (!writeRegister(0x1A, 0x04)) return false;  // DLPF ~21 Hz
  if (!writeRegister(0x1C, 0x00)) return false;  // accelerometer +/-2g
  uint8_t accelConfig = 0xff;
  if (!readRegister(0x1C, accelConfig)) return false;
  return (accelConfig & 0x18) == 0;
}

bool readAcceleration(float a[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;

  int16_t x = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t y = (int16_t)((Wire.read() << 8) | Wire.read());
  int16_t z = (int16_t)((Wire.read() << 8) | Wire.read());
  const float multiplier = G_MPS2 / 16384.0f;
  a[0] = x * multiplier;
  a[1] = y * multiplier;
  a[2] = z * multiplier;
  return true;
}

AccStats measure(uint8_t channel, int samples) {
  AccStats result = {};
  if (!selectChannel(channel)) {
    result.failed = samples;
    return result;
  }
  // Let the module settle after positioning it.
  delay(500);
  double sum[3] = {0,0,0};
  double sumMag = 0;
  double sumMag2 = 0;
  for (int k = 0; k < samples; ++k) {
    float a[3];
    if (readAcceleration(a)) {
      for (int j = 0; j < 3; ++j) sum[j] += a[j];
      float mag = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
      sumMag += mag;
      sumMag2 += (double)mag * mag;
      ++result.valid;
    } else {
      ++result.failed;
    }
    delay(10);
  }
  if (result.valid > 0) {
    for (int j = 0; j < 3; ++j)
      result.mean[j] = sum[j] / result.valid;
    result.meanMagnitude = sumMag / result.valid;
    double variance = sumMag2 / result.valid -
                      (sumMag / result.valid) * (sumMag / result.valid);
    result.sdMagnitude = sqrtf((float)(variance > 0 ? variance : 0));
  }
  return result;
}

void printPrompt() {
  if (selectedSensor < 0 || nextFace >= 6) return;
  Serial.printf("\nMPU%d: dat truc %s HUONG LEN tren (theo dau gia toc),\n",
                selectedSensor + 1, faceNames[nextFace]);
  Serial.println("giu yen, go 'r' de xem truc, go 's' de lay 200 mau.");
  Serial.printf("Buoc %d/6\n", nextFace + 1);
}

void storeFace() {
  if (selectedSensor < 0 || nextFace >= 6) {
    Serial.println("Hay chon cam bien 1..6 truoc.");
    return;
  }
  int ch = selectedSensor;
  if (!sensorReady[ch]) {
    sensorReady[ch] = initSensor(ch);
    if (!sensorReady[ch]) {
      Serial.println("INIT ERROR; khong thu duoc mau.");
      return;
    }
  }
  AccStats m = measure(ch, N_SAMPLES);
  Serial.printf("MPU%d %s VALID=%d FAILED=%d\n", ch+1,
                faceNames[nextFace], m.valid, m.failed);
  Serial.printf("MEAN Ax=%+.3f Ay=%+.3f Az=%+.3f MAG=%.3f SD=%.3f\n",
                m.mean[0], m.mean[1], m.mean[2],
                m.meanMagnitude, m.sdMagnitude);
  if (m.valid < 190) {
    Serial.println("RETRY: Loi doc qua nhieu.");
    return;
  }
  if (m.sdMagnitude > 0.25f) {
    Serial.println("RETRY: Cam bien dang rung/chuyen dong.");
    return;
  }
  uint8_t axis = faceAxis[nextFace];
  int8_t sign = faceSign[nextFace];
  if (m.mean[axis] * sign < 5.0f) {
    Serial.println("RETRY: Sai huong truc, hay xoay cam bien.");
    return;
  }
  for (int j = 0; j < 3; ++j) {
    if (j != axis && fabsf(m.mean[j]) > 3.5f) {
      Serial.println("RETRY: Truc chua huong thang dung; dat lai cho vuong goc.");
      return;
    }
  }
  for (int j = 0; j < 3; ++j)
    faces[ch][nextFace][j] = m.mean[j];
  ++nextFace;
  if (nextFace < 6) {
    printPrompt();
    return;
  }

  const uint8_t positiveFace[3] = {2,4,0};
  const uint8_t negativeFace[3] = {3,5,1};
  bool ok = true;
  for (int j = 0; j < 3; ++j) {
    float p = faces[ch][positiveFace[j]][j];
    float n = faces[ch][negativeFace[j]][j];
    float difference = p - n;
    if (difference < 12.0f || difference > 27.0f) {
      Serial.printf("AXIS %d: raw span %.3f; data bat thuong.\n", j, difference);
      ok = false;
      continue;
    }
    accelBias[ch][j] = (p + n) / 2.0f;
    accelScale[ch][j] = (2.0f * G_MPS2) / difference;
  }
  accelCalibrated[ch] = ok;
  if (!ok) {
    Serial.printf("MPU%d: CAL FAILED, can do lai.\n", ch+1);
    return;
  }
  Serial.printf("\nMPU%d ACCEL CAL COMPLETE\n", ch+1);
  Serial.printf("BIAS X=%+.6f Y=%+.6f Z=%+.6f (m/s2)\n",
                accelBias[ch][0], accelBias[ch][1], accelBias[ch][2]);
  Serial.printf("SCALE X=%.6f Y=%.6f Z=%.6f\n",
                accelScale[ch][0], accelScale[ch][1], accelScale[ch][2]);
  Serial.println("SAVE THE BIAS AND SCALE VALUES; they are RAM-only.");
  Serial.println("Go 'v' de kiem tra, hoac chon MPU tiep theo (1..6).");
}

void verifyCalibrated() {
  Serial.println("\n--- ACCEL VERIFICATION ---");
  for (int ch = 0; ch < SENSOR_COUNT; ++ch) {
    if (!accelCalibrated[ch]) {
      Serial.printf("MPU%d: NOT CALIBRATED\n", ch+1);
      continue;
    }
    AccStats m = measure(ch, 50);
    if (m.valid < 45) {
      Serial.printf("MPU%d: READ ERROR\n", ch+1);
      continue;
    }
    float a[3];
    for (int j = 0; j < 3; ++j)
      a[j] = (m.mean[j] - accelBias[ch][j]) * accelScale[ch][j];
    float magnitude = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    Serial.printf("MPU%d corrected: Ax=%+.3f Ay=%+.3f Az=%+.3f MAG=%.3f ERROR=%+.2f%%\n",
                  ch+1, a[0], a[1], a[2], magnitude,
                  100.0f * (magnitude/G_MPS2-1.0f));
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(100);
  Serial.println("=== 6 MPU6050 ACCEL 6-FACE CALIBRATION ===");
  for (int i = 0; i < SENSOR_COUNT; ++i) {
    sensorReady[i] = initSensor(i);
    Serial.printf("MPU%d (%s): %s\n", i+1, sensorNames[i],
                  sensorReady[i] ? "OK" : "INIT ERROR");
  }
  Serial.println("Moi lan chi hieu chuan 1 MPU. Chu y dong nhat huong truc.");
  Serial.println("Go 1..6 de chon MPU; s = lay mau; r = xem gia tri; v = verify.");
}

void loop() {
  if (!Serial.available()) return;
  char cmd = (char)Serial.read();
  if (cmd >= '1' && cmd <= '6') {
    selectedSensor = cmd - '1';
    nextFace = 0;
    accelCalibrated[selectedSensor] = false;
    Serial.printf("\nCHON MPU%d - %s\n", selectedSensor+1,
                  sensorNames[selectedSensor]);
    printPrompt();
  } else if (cmd == 's' || cmd == 'S') {
    storeFace();
  } else if (cmd == 'r' || cmd == 'R') {
    if (selectedSensor < 0) {
      Serial.println("Hay chon MPU 1..6 truoc.");
    } else {
      AccStats m = measure(selectedSensor, 20);
      Serial.printf("PREVIEW MPU%d VALID=%d Ax=%+.3f Ay=%+.3f Az=%+.3f\n",
                    selectedSensor+1, m.valid,
                    m.mean[0], m.mean[1], m.mean[2]);
    }
  } else if (cmd == 'v' || cmd == 'V') {
    verifyCalibrated();
  }
}
