#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

// ESP32 DevKit V1 + TCA9548A + 6 MPU6050-compatible IMUs
// 1: back upper, 2: left upper arm, 3: left forearm,
// 4: right upper arm, 5: right forearm, 6: hip.
// Auto face detection. No 's' or 'r' required.

constexpr uint8_t SDA_PIN = 21;
constexpr uint8_t SCL_PIN = 22;
constexpr uint8_t TCA_ADDR = 0x70;
constexpr uint8_t MPU_ADDR = 0x68;
constexpr uint8_t SENSOR_COUNT = 6;
constexpr float G = 9.80665f;
constexpr int WINDOW_SAMPLES = 200;
constexpr unsigned long SAMPLE_INTERVAL_MS = 20;
constexpr float MAX_AXIS_SD = 0.20f;  // m/s^2, stationary test

// Face indices: 0:+Z 1:-Z 2:+X 3:-X 4:+Y 5:-Y
const char *FACE_NAME[6] = {"+Z", "-Z", "+X", "-X", "+Y", "-Y"};
const uint8_t FACE_AXIS[6] = {2, 2, 0, 0, 1, 1};
const int8_t FACE_SIGN[6] = {1, -1, 1, -1, 1, -1};
const char *SENSOR_NAME[SENSOR_COUNT] = {
  "LUNG TREN", "CANH TAY TRAI", "CANG TAY TRAI",
  "CANH TAY PHAI", "CANG TAY PHAI", "HONG"
};

struct Accel {
  float v[3];
};

struct Window {
  int face = -1;
  int count = 0;
  float mean[3] = {0, 0, 0};
  float m2[3] = {0, 0, 0};
};

bool sensorOK[SENSOR_COUNT] = {false};
bool faceDone[SENSOR_COUNT][6] = {{false}};
bool calibrated[SENSOR_COUNT] = {false};
float faceValues[SENSOR_COUNT][6][3] = {{{0}}};
float bias[SENSOR_COUNT][3] = {{0}};
float scaleFactor[SENSOR_COUNT][3] = {{1, 1, 1}, {1, 1, 1}, {1, 1, 1},
                                        {1, 1, 1}, {1, 1, 1}, {1, 1, 1}};
uint8_t selected = 0;
Window win;
unsigned long lastSample = 0;
unsigned long lastErrorReport = 0;

// Explicit prototypes avoid .ino preprocessor ordering issues.
bool selectChannel(uint8_t ch);
bool writeRegister(uint8_t reg, uint8_t value);
bool readRegister(uint8_t reg, uint8_t &value);
bool initSensor(uint8_t ch);
bool readAccel(uint8_t ch, Accel &a);
int detectFace(const Accel &a);
void resetWindow();
void updateWindow(const Accel &a);
void completeWindow();
void computeCalibration(uint8_t s);
void saveCalibration(uint8_t s);
void loadCalibrations();
void resetSelected();
void printStatus();
void verifySelected();
void printHelp();
void handleCommand(char ch);

bool selectChannel(uint8_t ch) {
  if (ch >= 8) return false;
  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1u << ch));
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

bool initSensor(uint8_t ch) {
  if (!selectChannel(ch)) return false;
  uint8_t id = 0;
  if (!readRegister(0x75, id)) return false;
  Serial.printf("MPU%d WHO_AM_I=0x%02X : ", ch + 1, id);
  // Observed IDs on the user's modules include 0x68, 0x70, and 0x74.
  if (id != 0x68 && id != 0x70 && id != 0x74) {
    Serial.println("UNKNOWN ID - STOP");
    return false;
  }
  if (!writeRegister(0x6B, 0x01)) return false; // wake up
  delay(70);
  if (!writeRegister(0x1A, 0x04)) return false; // ~21Hz low pass
  if (!writeRegister(0x1B, 0x00)) return false; // gyro +/-250 dps
  if (!writeRegister(0x1C, 0x00)) return false; // accel +/-2g
  uint8_t cfg;
  if (!readRegister(0x1C, cfg) || cfg != 0x00) return false;
  Serial.println("INIT OK");
  return true;
}

bool readAccel(uint8_t ch, Accel &a) {
  if (!selectChannel(ch)) return false;
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;
  for (int j = 0; j < 3; ++j) {
    int16_t raw = (int16_t)((Wire.read() << 8) | Wire.read());
    a.v[j] = raw * (G / 16384.0f);
  }
  return true;
}

// Auto-identify which sensor axis is most aligned with gravity.
// Use direction, NOT |a| ~ 9.81: MPU1 is uncalibrated (8.27/+Z, -11.54/-Z).
int detectFace(const Accel &a) {
  const float x = a.v[0], y = a.v[1], z = a.v[2];
  const float mag = sqrtf(x*x + y*y + z*z);
  if (mag < 6.0f || mag > 13.5f) return -1;
  uint8_t axis = 0;
  if (fabsf(y) > fabsf(a.v[axis])) axis = 1;
  if (fabsf(z) > fabsf(a.v[axis])) axis = 2;
  if (fabsf(a.v[axis]) < 6.0f) return -1;
  if (fabsf(a.v[axis]) / mag < 0.94f) return -1;
  // Axis index maps to FACE_NAME order.
  if (axis == 2) return a.v[2] >= 0 ? 0 : 1;
  if (axis == 0) return a.v[0] >= 0 ? 2 : 3;
  return a.v[1] >= 0 ? 4 : 5;
}

void resetWindow() { win = Window(); }

void updateWindow(const Accel &a) {
  ++win.count;
  for (int j = 0; j < 3; ++j) {
    float delta = a.v[j] - win.mean[j];
    win.mean[j] += delta / win.count;
    win.m2[j] += delta * (a.v[j] - win.mean[j]);
  }
}

bool allFacesDone(uint8_t s) {
  for (int i = 0; i < 6; ++i) if (!faceDone[s][i]) return false;
  return true;
}

void completeWindow() {
  float sd[3] = {0, 0, 0};
  bool stable = true;
  for (int j = 0; j < 3; ++j) {
    sd[j] = sqrtf(win.m2[j] / (win.count - 1));
    if (sd[j] > MAX_AXIS_SD) stable = false;
  }
  int face = win.face;
  if (!stable) {
    Serial.printf("MPU%d %s: DANG RUNG (SD=%.3f %.3f %.3f); thu lai tu dong\n",
                  selected + 1, FACE_NAME[face], sd[0], sd[1], sd[2]);
    resetWindow();
    return;
  }

  for (int j = 0; j < 3; ++j) faceValues[selected][face][j] = win.mean[j];
  faceDone[selected][face] = true;
  Serial.printf("\n>>> MPU%d: DA LUU MAT %s (%d mau, SD=%.3f/%.3f/%.3f)\n",
                selected + 1, FACE_NAME[face], win.count, sd[0], sd[1], sd[2]);
  Serial.printf("    Ax=%+.3f Ay=%+.3f Az=%+.3f m/s2\n",
                win.mean[0], win.mean[1], win.mean[2]);
  resetWindow();

  if (allFacesDone(selected)) {
    computeCalibration(selected);
  } else {
    Serial.println("Xoay MPU sang MAT CHUA DO; giu yen de tu luu.");
    printStatus();
  }
}

void saveCalibration(uint8_t s) {
  Preferences pref;
  if (!pref.begin("imu6cal", false)) {
    Serial.println("WARNING: KHONG MO DUOC NVS, HAY CHEP HE SO RA");
    return;
  }
  for (int j = 0; j < 3; ++j) {
    String bk = "b" + String(s) + String(j);
    String sk = "k" + String(s) + String(j);
    pref.putFloat(bk.c_str(), bias[s][j]);
    pref.putFloat(sk.c_str(), scaleFactor[s][j]);
  }
  String ok = "ok" + String(s);
  pref.putBool(ok.c_str(), true);
  pref.end();
}

void loadCalibrations() {
  Preferences pref;
  if (!pref.begin("imu6cal", true)) return;
  for (int s = 0; s < SENSOR_COUNT; ++s) {
    String ok = "ok" + String(s);
    if (!pref.getBool(ok.c_str(), false)) continue;
    calibrated[s] = true;
    for (int j = 0; j < 3; ++j) {
      String bk = "b" + String(s) + String(j);
      String sk = "k" + String(s) + String(j);
      bias[s][j] = pref.getFloat(bk.c_str(), 0.0f);
      scaleFactor[s][j] = pref.getFloat(sk.c_str(), 1.0f);
    }
  }
  pref.end();
}

void computeCalibration(uint8_t s) {
  const uint8_t positive[3] = {2, 4, 0}; // +X, +Y, +Z
  const uint8_t negative[3] = {3, 5, 1}; // -X, -Y, -Z
  float b[3], k[3];
  for (int j = 0; j < 3; ++j) {
    float pos = faceValues[s][positive[j]][j];
    float neg = faceValues[s][negative[j]][j];
    float span = pos - neg;
    if (span < 13.0f || span > 27.0f) {
      Serial.printf("ERROR: MPU%d TRUC %c SPAN=%.3f KHONG HOP LY\n", s+1, 'X'+j, span);
      Serial.println("Nhap c de do lai MPU nay, kiem tra huong va nguon.");
      return;
    }
    b[j] = (pos + neg) / 2.0f;
    k[j] = (2.0f * G) / span;
  }
  for (int j = 0; j < 3; ++j) {
    bias[s][j] = b[j];
    scaleFactor[s][j] = k[j];
  }
  calibrated[s] = true;
  saveCalibration(s);
  Serial.printf("\n========== MPU%d CAL COMPLETE ==========\n", s + 1);
  Serial.printf("BIAS : X=%+.6f Y=%+.6f Z=%+.6f (m/s2)\n", b[0], b[1], b[2]);
  Serial.printf("SCALE: X=%.6f Y=%.6f Z=%.6f\n", k[0], k[1], k[2]);
  Serial.println("DA LUU VAO NVS ESP32.");
  Serial.println("AUTO VERIFY: 100 MAU MOI TAI HUONG HIEN TAI...");
  verifySelected();
  Serial.println("Chon 2...6 de hieu chuan MPU tiep theo.");
}

void printStatus() {
  Serial.printf("\nMPU%d (%s): ", selected + 1, SENSOR_NAME[selected]);
  if (!sensorOK[selected]) { Serial.println("SENSOR INIT ERROR"); return; }
  if (calibrated[selected]) {
    Serial.println("DA HIEU CHUAN (NVS)");
    for (int j = 0; j < 3; ++j) {
      Serial.printf("%c: bias=%+.6f, scale=%.6f\n", 'X'+j, bias[selected][j], scaleFactor[selected][j]);
    }
    return;
  }
  for (int f = 0; f < 6; ++f) {
    Serial.printf(" %s=%s", FACE_NAME[f], faceDone[selected][f] ? "OK" : "--");
  }
  Serial.println();
}

void resetSelected() {
  Preferences pref;
  if (pref.begin("imu6cal", false)) {
    String ok = "ok" + String(selected);
    pref.putBool(ok.c_str(), false);
    pref.end();
  }
  calibrated[selected] = false;
  for (int f = 0; f < 6; ++f) faceDone[selected][f] = false;
  for (int j = 0; j < 3; ++j) {
    bias[selected][j] = 0;
    scaleFactor[selected][j] = 1;
  }
  resetWindow();
  Serial.printf("MPU%d: DA XOA HIEU CHUAN. TU NHAN DIEN 6 MAT LAI.\n", selected + 1);
}

void verifySelected() {
  if (!calibrated[selected]) {
    Serial.println("CHUA HIEU CHUAN DU 6 MAT.");
    return;
  }
  float sum[3] = {0, 0, 0};
  float sumMag = 0;
  int good = 0;
  for (int n = 0; n < 100; ++n) {
    Accel a;
    if (readAccel(selected, a)) {
      float v[3];
      for (int j=0; j<3; ++j) {
        v[j] = (a.v[j] - bias[selected][j]) * scaleFactor[selected][j];
        sum[j] += v[j];
      }
      sumMag += sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
      good++;
    }
    delay(15);
  }
  if (good < 95) {
    Serial.printf("MPU%d VERIFY READ ERROR (%d/100)\n", selected+1, good);
    return;
  }
  float mag = sumMag / good;
  Serial.printf("MPU%d: X=%+.3f Y=%+.3f Z=%+.3f; |a|=%.3f; ERROR=%+.2f%% (%d mau)\n",
                selected+1, sum[0]/good, sum[1]/good, sum[2]/good,
                mag, (mag/G - 1.0f)*100.0f, good);
  Serial.println("Can thu them cac huong nghieng DOC LAP, khong chi 6 mat da dung de fit.");
}

void printHelp() {
  Serial.println("\n=== TU DONG HIEU CHUAN GIA TOC 6 MAT ===");
  Serial.println("1..6: Chon MPU (chuyen lan luot tung MPU)");
  Serial.println("KHONG CAN r/s: Xoay mat +Z,-Z,+X,-X,+Y,-Y tuy y.");
  Serial.println("Giu yen ~4 giay; may tu nhan mat va luu 200 mau.");
  Serial.println("p: xem trang thai/he so; v: kiem tra sau hieu chuan");
  Serial.println("c: XOA he so MPU dang chon de do lai; h: huong dan");
  Serial.println("Gia tri duoc luu trong NVS cua ESP32.");
  printStatus();
}

void handleCommand(char ch) {
  if (ch >= '1' && ch <= '6') {
    selected = ch - '1';
    resetWindow();
    printStatus();
    if (!calibrated[selected]) Serial.println("Xoay MPU va GIU YEN; tu dong chup 6 mat.");
  } else if (ch == 'p') printStatus();
  else if (ch == 'v') verifySelected();
  else if (ch == 'c') resetSelected();
  else if (ch == 'h') printHelp();
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(100);
  Serial.println("BOOT - TCA9548A + 6 MPU6050/MPU6500 variants");
  for (uint8_t s = 0; s < SENSOR_COUNT; ++s) {
    sensorOK[s] = initSensor(s);
    if (!sensorOK[s]) Serial.printf("MPU%d INIT FAILED\n", s+1);
  }
  loadCalibrations();
  Serial.println("Giu yen cam bien, cho 5 giay...");
  delay(5000);
  printHelp();
}

void loop() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch != '\n' && ch != '\r' && ch != ' ') handleCommand(ch);
  }

  if (calibrated[selected] || !sensorOK[selected]) { delay(30); return; }
  if (millis() - lastSample < SAMPLE_INTERVAL_MS) return;
  lastSample = millis();
  Accel a;
  if (!readAccel(selected, a)) {
    resetWindow();
    if (millis() - lastErrorReport > 2000) {
      Serial.printf("MPU%d READ ERROR - kiem tra day\n", selected+1);
      lastErrorReport = millis();
    }
    return;
  }

  int face = detectFace(a);
  if (face < 0 || faceDone[selected][face]) {
    if (win.count > 0) resetWindow();
    return;
  }
  if (win.face != face) {
    resetWindow();
    win.face = face;
    Serial.printf("MPU%d PHAT HIEN MAT %s: GIU YEN KHOANG 4 GIAY...\n",
                  selected+1, FACE_NAME[face]);
  }
  updateWindow(a);
  if (win.count == WINDOW_SAMPLES) completeWindow();
}
