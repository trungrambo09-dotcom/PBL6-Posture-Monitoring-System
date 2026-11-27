
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>

// =====================================
// HARDWARE
// =====================================

#define SDA_PIN 21
#define SCL_PIN 22
#define TCA_ADDR 0x70
#define MPU_ADDR 0x68
#define N 6

const char* WIFI_NAME = "PBL6_IMU_TEST";
const char* WIFI_PASS = "pbl6test";

// =====================================
// ACCELEROMETER CALIBRATION
// =====================================

const float accBias[N][3] = {
  {-0.2955f,-0.0615f,-1.6320f},
  {+0.1255f,-0.0955f,+0.4560f},
  {+0.0130f,-0.0060f,-0.2420f},
  {+0.5360f,-0.1040f,+0.5870f},
  {+0.2950f,-0.1925f,+0.3830f},
  {+0.0275f,-0.1150f,+0.3760f}
};

const float accScale[N][3] = {
  {1.001854f,1.000117f,0.987578f},
  {0.996965f,1.000730f,0.978415f},
  {0.999149f,0.998437f,0.986485f},
  {0.999557f,0.994690f,0.974622f},
  {0.996408f,1.005140f,0.974042f},
  {1.003289f,1.000474f,0.982237f}
};

const char* names[N] = {
  "Upper back",
  "Left upper arm",
  "Left forearm",
  "Right upper arm",
  "Right forearm",
  "Hip"
};

// =====================================
// DATA STRUCTURE
// =====================================

struct SensorData {
  float a[3];
  float g[3];
};

Preferences prefs;
WebServer web(80);

bool sensorOK[N] = {};

float gyroOffset[N][3] = {};
float zeroAngle[N] = {};
float angles[N] = {};
float rollZero[N] = {};
float rollAngles[N] = {};

SensorData latestData[N] = {};

bool rollZeroReady = false;
bool zeroReady = false;
bool sensorsHealthy = false;
bool filterReady = false;
bool nvsReady = false;

float rawBend = 0;
float filteredBend = 0;

float trunkFlex = 0;
float trunkLateral = 0;

float leftShoulder = 0;
float leftElbow = 0;
float rightShoulder = 0;
float rightElbow = 0;

float leftArmMetric = 0;
float rightArmMetric = 0;

// =====================================
// RISK STATES
// =====================================

enum Risk {
  ACCEPTABLE,
  WARNING,
  CRITICAL
};

Risk risk = ACCEPTABLE;
Risk trunkRisk = ACCEPTABLE;
Risk lateralRisk = ACCEPTABLE;
Risk leftArmRisk = ACCEPTABLE;
Risk rightArmRisk = ACCEPTABLE;

bool alertOn = false;

uint32_t warningStart = 0;

uint32_t sampleCount = 0;
uint32_t readErrors = 0;
uint32_t lastSampleUs = 0;
uint32_t lastPrintMs = 0;
uint32_t lastDataMs = 0;

// =====================================
// RISK PARAMETERS
// =====================================

const float EMA_ALPHA = 0.30f;

const float WARN_ON = 20.0f;
const float WARN_OFF = 18.0f;

const float CRIT_ON = 60.0f;
const float CRIT_OFF = 58.0f;

const uint32_t HOLD_MS = 4000;

// Initial engineering values.
// Must be validated using collected experimental data.

const float ARM_WARN_ON = 25.0f;
const float ARM_WARN_OFF = 22.0f;
const float ARM_CRIT_ON = 60.0f;
const float ARM_CRIT_OFF = 55.0f;

const float LAT_WARN_ON = 20.0f;
const float LAT_WARN_OFF = 18.0f;
const float LAT_CRIT_ON = 60.0f;
const float LAT_CRIT_OFF = 58.0f;

// =====================================
// TIMED TEST PROTOCOL S0-S6
// =====================================

struct ScenarioStep {
  const char* label;
  uint32_t durationMs;
};

struct ScenarioPlan {
  const char* id;
  const ScenarioStep* steps;
  uint8_t count;
};

// S0: 60 seconds
const ScenarioStep stepsS0[] = {
  {"Neutral sitting", 60000UL}
};

// S1: 10 seconds for each angle
const ScenarioStep stepsS1[] = {
  {"Trunk flexion 10 deg", 10000UL},
  {"Trunk flexion 30 deg", 10000UL},
  {"Trunk flexion 45 deg", 10000UL}
};

// S2: 15 seconds
const ScenarioStep stepsS2[] = {
  {"Slouched / trunk-pelvis", 15000UL}
};

// S3: 10 seconds each direction
const ScenarioStep stepsS3[] = {
  {"Lateral lean LEFT", 10000UL},
  {"Lateral lean RIGHT", 10000UL}
};

// S4: 90 seconds
const ScenarioStep stepsS4[] = {
  {"Normal keyboard typing", 90000UL}
};

// S5: 30 seconds each position
const ScenarioStep stepsS5[] = {
  {"Mouse NEAR", 30000UL},
  {"Reach mouse FAR", 30000UL}
};

// S6: 2, 3 and 6 seconds
const ScenarioStep stepsS6[] = {
  {"Short bend 2 seconds", 2000UL},
  {"Short bend 3 seconds", 3000UL},
  {"Short bend 6 seconds", 6000UL}
};

const ScenarioPlan scenarioPlans[] = {
  {"S0", stepsS0, 1},
  {"S1", stepsS1, 3},
  {"S2", stepsS2, 1},
  {"S3", stepsS3, 2},
  {"S4", stepsS4, 1},
  {"S5", stepsS5, 2},
  {"S6", stepsS6, 3}
};

// =====================================
// SESSION VARIABLES
// =====================================

char participantId[8] = "P01";
char scenarioId[4] = "S0";
char trialId[4] = "T1";

bool sessionActive = false;
bool rawLogEnabled = false;

uint8_t scenarioStepIndex = 0;

uint32_t sessionStartMs = 0;
uint32_t stepStartMs = 0;

uint32_t sessionSamplesStart = 0;
uint32_t sessionErrorsStart = 0;

uint32_t stateDurationMs[3] = {0, 0, 0};

uint32_t lastStateAccountingMs = 0;
uint32_t lastCsvMs = 0;

uint32_t completedSessions = 0;

float sessionAngleSum = 0;
float sessionAngleSqSum = 0;
float sessionAngleMax = 0;

uint32_t sessionAngleCount = 0;

// =====================================
// I2C / TCA9548A
// =====================================

bool selectTCA(uint8_t ch) {

  if (ch >= 8) return false;

  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1U << ch));

  return Wire.endTransmission() == 0;
}

bool writeReg(uint8_t reg, uint8_t val) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);

  return Wire.endTransmission() == 0;
}

bool readReg(uint8_t reg, uint8_t &val) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(
        (uint8_t)MPU_ADDR,
        (uint8_t)1) != 1)
    return false;

  val = Wire.read();

  return true;
}

// =====================================
// INITIALIZE MPU6050
// =====================================

bool initMPU(uint8_t ch) {

  if (!selectTCA(ch))
    return false;

  uint8_t id = 0;

  if (!readReg(0x75, id))
    return false;

  Serial.printf(
    "MPU%d ID=0x%02X\n",
    ch + 1, id
  );

  if (id != 0x68 &&
      id != 0x70 &&
      id != 0x74) {

    Serial.println("WARNING: UNKNOWN ID");
  }

  // Wake up MPU6050
  if (!writeReg(0x6B, 0x00))
    return false;

  delay(100);

  // DLPF
  if (!writeReg(0x1A, 0x04))
    return false;

  // Gyroscope +/- 250 deg/s
  if (!writeReg(0x1B, 0x00))
    return false;

  // Accelerometer +/- 2g
  if (!writeReg(0x1C, 0x00))
    return false;

  return true;
}

// =====================================
// READ MPU6050
// =====================================

bool readMPU(uint8_t ch, SensorData &d) {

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

  for (int i = 0; i < 14; i++)
    b[i] = Wire.read();

  for (int j = 0; j < 3; j++) {

    int p = 2 * j;

    int16_t a = (int16_t)(
      ((uint16_t)b[p] << 8) |
      b[p + 1]
    );

    p = 8 + 2 * j;

    int16_t g = (int16_t)(
      ((uint16_t)b[p] << 8) |
      b[p + 1]
    );

    d.a[j] =
      a * (9.80665f / 16384.0f);

    d.g[j] =
      g / 131.0f;
  }

  return true;
}

// =====================================
// PITCH CALCULATION
// =====================================

float pitch(uint8_t ch, const SensorData &d) {

  float ax =
    (d.a[0] - accBias[ch][0]) *
    accScale[ch][0];

  float az =
    (d.a[2] - accBias[ch][2]) *
    accScale[ch][2];

  return atan2f(-ax, az) * 57.2957795f;
}

float roll(uint8_t ch, const SensorData &d) {

  float ay =
    (d.a[1] - accBias[ch][1]) *
    accScale[ch][1];

  float az =
    (d.a[2] - accBias[ch][2]) *
    accScale[ch][2];

  return atan2f(ay, az) * 57.2957795f;
}

// =====================================
// ANGLE DIFFERENCE
// =====================================

float angleDiff(float a, float b) {

  float x = a - b;

  while (x > 180)
    x -= 360;

  while (x < -180)
    x += 360;

  return x;
}

// =====================================
// GYROSCOPE OFFSET CALIBRATION
// =====================================

void calibrateGyro() {

  double sum[N][3] = {};
  double sq[N][3] = {};

  int count[N] = {};
  int pass = 0;

  Serial.println("GYRO CAL: KEEP STILL");

  for (int k = 0; k < 300; k++) {

    for (int i = 0; i < N; i++) {

      if (!sensorOK[i])
        continue;

      SensorData d;

      if (!readMPU(i, d))
        continue;

      count[i]++;

      for (int j = 0; j < 3; j++) {

        sum[i][j] += d.g[j];

        sq[i][j] +=
          (double)d.g[j] * d.g[j];
      }
    }

    delay(10);
  }

  for (int i = 0; i < N; i++) {

    bool ok = count[i] >= 285;

    if (count[i]) {

      for (int j = 0; j < 3; j++) {

        double mean =
          sum[i][j] / count[i];

        double v =
          sq[i][j] / count[i] -
          mean * mean;

        if (v < 0)
          v = 0;

        gyroOffset[i][j] =
          mean;

        if (sqrt(v) > 0.80)
          ok = false;
      }
    }

    if (ok)
      pass++;

    Serial.printf(
      "MPU%d GYRO %s\n",
      i + 1,
      ok ? "OK" : "UNSTABLE"
    );
  }

  Serial.printf(
    "GYRO CAL: %d/6\n",
    pass
  );
}

// =====================================
// RESET RISK
// =====================================

void resetRisk() {

  risk = ACCEPTABLE;

  trunkRisk = lateralRisk =
    leftArmRisk = rightArmRisk = ACCEPTABLE;

  alertOn = false;
  warningStart = 0;
  filterReady = false;
}

// =====================================
// LOAD NEUTRAL ZERO FROM NVS
// =====================================

void loadZero() {

  if (!nvsReady) return;

  if (!prefs.getBool("valid", false)) return;

  if (prefs.getBytesLength("zero") != sizeof(zeroAngle)) return;

  if (prefs.getBytesLength("zeroR") != sizeof(rollZero)) return;

  float savedPitch[N];
  float savedRoll[N];

  if (prefs.getBytes(
        "zero",
        savedPitch,
        sizeof(savedPitch)) != sizeof(savedPitch))
    return;

  if (prefs.getBytes(
        "zeroR",
        savedRoll,
        sizeof(savedRoll)) != sizeof(savedRoll))
    return;

  for (int i = 0; i < N; i++) {

    if (!isfinite(savedPitch[i]) ||
        fabsf(savedPitch[i]) > 180)
      return;

    if (!isfinite(savedRoll[i]) ||
        fabsf(savedRoll[i]) > 180)
      return;
  }

  memcpy(zeroAngle, savedPitch, sizeof(savedPitch));
  memcpy(rollZero, savedRoll, sizeof(savedRoll));

  zeroReady = true;
  rollZeroReady = true;

  Serial.println("SAVED PITCH + ROLL ZERO RESTORED");
}

// =====================================
// NEUTRAL POSTURE CALIBRATION
// SERIAL COMMAND: z
// =====================================

void calibrateZero() {

  if (sessionActive) {

    Serial.println("STOP ACTIVE SESSION BEFORE CALIBRATION");
    return;
  }

  uint32_t beginMs = millis();

  double sumP[N] = {}, sqP[N] = {};
  double sumR[N] = {}, sqR[N] = {};

  float newPitchZero[N] = {};
  float newRollZero[N] = {};

  Serial.println();
  Serial.println("NEUTRAL CALIBRATION: SIT STRAIGHT, KEEP STILL");

  for (int k = 0; k < 50; k++) {

    for (int i = 0; i < N; i++) {

      SensorData d;

      if (!sensorOK[i] || !readMPU(i, d)) {

        Serial.printf(
          "MPU%d READ FAILED - CALIBRATION ABORTED\n",
          i + 1
        );

        return;
      }

      float p = pitch(i, d);
      float r = roll(i, d);

      sumP[i] += p;
      sqP[i] += (double)p * p;

      sumR[i] += r;
      sqR[i] += (double)r * r;
    }

    delay(10);
  }

  for (int i = 0; i < N; i++) {

    double mp = sumP[i] / 50.0;
    double vp = sqP[i] / 50.0 - mp * mp;

    double mr = sumR[i] / 50.0;
    double vr = sqR[i] / 50.0 - mr * mr;

    if (vp < 0) vp = 0;
    if (vr < 0) vr = 0;

    if (sqrt(vp) > 1.0 || sqrt(vr) > 1.0) {

      Serial.printf(
        "MPU%d MOVING: CALIBRATION FAILED\n",
        i + 1
      );

      return;
    }

    newPitchZero[i] = (float)mp;
    newRollZero[i] = (float)mr;
  }

  memcpy(zeroAngle, newPitchZero, sizeof(newPitchZero));
  memcpy(rollZero, newRollZero, sizeof(newRollZero));

  zeroReady = true;
  rollZeroReady = true;

  resetRisk();

  bool saved = false;

  if (nvsReady) {

    prefs.putBool("valid", false);

    bool pOK =
      prefs.putBytes(
        "zero",
        zeroAngle,
        sizeof(zeroAngle)
      ) == sizeof(zeroAngle);

    bool rOK =
      prefs.putBytes(
        "zeroR",
        rollZero,
        sizeof(rollZero)
      ) == sizeof(rollZero);

    saved = pOK && rOK;

    if (saved)
      saved = prefs.putBool("valid", true);
  }

  for (int i = 0; i < N; i++) {

    Serial.printf(
      "MPU%d ZERO_P=%.2f ZERO_R=%.2f deg\n",
      i + 1,
      zeroAngle[i],
      rollZero[i]
    );
  }

  Serial.printf(
    "ZERO CAL TIME: %lu ms | NVS: %s\n",
    (unsigned long)(millis() - beginMs),
    saved ? "OK" : "FAILED"
  );

  Serial.println("NEUTRAL CALIBRATION DONE");
}

// =====================================
// RISK TEXT
// =====================================

const char* riskText(Risk s) {

  if (s == ACCEPTABLE)
    return "ACCEPTABLE";

  if (s == WARNING)
    return "WARNING";

  return "CRITICAL";
}

// =====================================
// REGION-BASED RISK EVALUATION
// =====================================

Risk classifyRegion(
  float magnitude,
  Risk previous,
  float warnOn,
  float warnOff,
  float critOn,
  float critOff
) {

  if (previous == CRITICAL) {

    if (magnitude > critOff)
      return CRITICAL;

    return (magnitude > warnOff)
      ? WARNING
      : ACCEPTABLE;
  }

  if (magnitude > critOn)
    return CRITICAL;

  if (previous == WARNING) {

    return (magnitude > warnOff)
      ? WARNING
      : ACCEPTABLE;
  }

  return (magnitude > warnOn)
    ? WARNING
    : ACCEPTABLE;
}

Risk maxRisk(Risk a, Risk b) {

  return ((int)a >= (int)b) ? a : b;
}

void evaluateRisk(uint32_t now) {

  trunkRisk = classifyRegion(
    fabsf(trunkFlex),
    trunkRisk,
    WARN_ON,
    WARN_OFF,
    CRIT_ON,
    CRIT_OFF
  );

  lateralRisk = classifyRegion(
    fabsf(trunkLateral),
    lateralRisk,
    LAT_WARN_ON,
    LAT_WARN_OFF,
    LAT_CRIT_ON,
    LAT_CRIT_OFF
  );

  leftArmRisk = classifyRegion(
    leftArmMetric,
    leftArmRisk,
    ARM_WARN_ON,
    ARM_WARN_OFF,
    ARM_CRIT_ON,
    ARM_CRIT_OFF
  );

  rightArmRisk = classifyRegion(
    rightArmMetric,
    rightArmRisk,
    ARM_WARN_ON,
    ARM_WARN_OFF,
    ARM_CRIT_ON,
    ARM_CRIT_OFF
  );

  Risk next = maxRisk(
    maxRisk(trunkRisk, lateralRisk),
    maxRisk(leftArmRisk, rightArmRisk)
  );

  if (next != risk) {

    risk = next;

    warningStart =
      (risk == WARNING) ? now : 0;

    Serial.printf(
      "EVENT,%lu,STATE,%s,TRUNK=%.2f,LATERAL=%.2f,LARM=%.2f,RARM=%.2f\n",
      (unsigned long)now,
      riskText(risk),
      trunkFlex,
      trunkLateral,
      leftArmMetric,
      rightArmMetric
    );
  }

  bool newAlert = false;

  if (risk == CRITICAL)
    newAlert = true;

  else if (risk == WARNING)
    newAlert = (uint32_t)(now - warningStart) >= HOLD_MS;

  if (newAlert != alertOn) {

    alertOn = newAlert;

    Serial.printf(
      "EVENT,%lu,ALERT,%s,STATE,%s\n",
      (unsigned long)now,
      alertOn ? "ON" : "OFF",
      riskText(risk)
    );
  }
}

// =====================================
// READ AND PROCESS ALL 6 SENSORS
// =====================================

void accountRiskDuration(uint32_t now) {

  if (!sessionActive) return;

  uint32_t dt = now - lastStateAccountingMs;

  if (dt > 250)
    dt = 250;

  stateDurationMs[(int)risk] += dt;

  lastStateAccountingMs = now;
}

void printCsvHeader() {

  Serial.println(
    "DATA,timestamp_ms,sample_id,participant,scenario,trial,step,step_label,step_elapsed_ms,step_remaining_ms,mpu1_pitch,mpu2_pitch,mpu3_pitch,mpu4_pitch,mpu5_pitch,mpu6_pitch,mpu1_roll,mpu2_roll,mpu3_roll,mpu4_roll,mpu5_roll,mpu6_roll,trunk_flex,trunk_lateral,left_shoulder,left_elbow,right_shoulder,right_elbow,left_arm_metric,right_arm_metric,state,alert"
  );

  if (rawLogEnabled) {

    Serial.println(
      "RAW_HEADER,timestamp_ms,sample_id,mpu1_ax,mpu1_ay,mpu1_az,mpu1_gx,mpu1_gy,mpu1_gz,mpu2_ax,mpu2_ay,mpu2_az,mpu2_gx,mpu2_gy,mpu2_gz,mpu3_ax,mpu3_ay,mpu3_az,mpu3_gx,mpu3_gy,mpu3_gz,mpu4_ax,mpu4_ay,mpu4_az,mpu4_gx,mpu4_gy,mpu4_gz,mpu5_ax,mpu5_ay,mpu5_az,mpu5_gx,mpu5_gy,mpu5_gz,mpu6_ax,mpu6_ay,mpu6_az,mpu6_gx,mpu6_gy,mpu6_gz"
    );
  }
}

void printSampleCsv(uint32_t now) {

  if (!sessionActive) return;

  const ScenarioPlan &plan =
    scenarioPlans[scenarioId[1] - '0'];

  uint32_t elapsed = now - stepStartMs;

  uint32_t duration =
    plan.steps[scenarioStepIndex].durationMs;

  uint32_t remaining =
    (elapsed >= duration) ? 0 : duration - elapsed;

  Serial.printf(
    "DATA,%lu,%lu,%s,%s,%s,%u,\"%s\",%lu,%lu",
    (unsigned long)now,
    (unsigned long)sampleCount,
    participantId,
    scenarioId,
    trialId,
    scenarioStepIndex + 1,
    plan.steps[scenarioStepIndex].label,
    (unsigned long)elapsed,
    (unsigned long)remaining
  );

  for (int i = 0; i < N; i++)
    Serial.printf(",%.2f", angles[i]);

  for (int i = 0; i < N; i++)
    Serial.printf(",%.2f", rollAngles[i]);

  Serial.printf(
    ",%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%u\n",
    trunkFlex,
    trunkLateral,
    leftShoulder,
    leftElbow,
    rightShoulder,
    rightElbow,
    leftArmMetric,
    rightArmMetric,
    riskText(risk),
    alertOn ? 1 : 0
  );

  if (rawLogEnabled) {

    Serial.printf(
      "RAW,%lu,%lu",
      (unsigned long)now,
      (unsigned long)sampleCount
    );

    for (int i = 0; i < N; i++) {

      for (int j = 0; j < 3; j++)
        Serial.printf(",%.3f", latestData[i].a[j]);

      for (int j = 0; j < 3; j++)
        Serial.printf(",%.3f", latestData[i].g[j]);
    }

    Serial.println();
  }
}

void sampleAll() {

  float p[N], r[N];

  for (int i = 0; i < N; i++) {

    SensorData d;

    if (!sensorOK[i] || !readMPU(i, d)) {

      readErrors++;
      sensorsHealthy = false;

      resetRisk();

      return;
    }

    latestData[i] = d;

    p[i] = pitch(i, d);
    r[i] = roll(i, d);
  }

  sensorsHealthy = true;

  sampleCount++;

  lastDataMs = millis();

  if (!zeroReady || !rollZeroReady)
    return;

  for (int i = 0; i < N; i++) {

    angles[i] =
      angleDiff(p[i], zeroAngle[i]);

    rollAngles[i] =
      angleDiff(r[i], rollZero[i]);
  }

  // Trunk: MPU1 + MPU6
  trunkFlex =
    angleDiff(angles[0], angles[5]);

  trunkLateral =
    angleDiff(rollAngles[0], rollAngles[5]);

  // Left arm: MPU2 + MPU3
  leftShoulder = angles[1];

  leftElbow =
    angleDiff(angles[2], angles[1]);

  // Right arm: MPU4 + MPU5
  rightShoulder = angles[3];

  rightElbow =
    angleDiff(angles[4], angles[3]);

  leftArmMetric =
    fmaxf(
      fabsf(leftShoulder),
      fabsf(leftElbow)
    );

  rightArmMetric =
    fmaxf(
      fabsf(rightShoulder),
      fabsf(rightElbow)
    );

  rawBend = trunkFlex;

  if (!filterReady) {

    filteredBend = rawBend;
    filterReady = true;

  } else {

    filteredBend =
      EMA_ALPHA * rawBend +
      (1.0f - EMA_ALPHA) * filteredBend;
  }

  trunkFlex = filteredBend;

  uint32_t now = millis();

  accountRiskDuration(now);

  evaluateRisk(now);

  if (sessionActive) {

    float a = fabsf(trunkFlex);

    sessionAngleSum += a;
    sessionAngleSqSum += a * a;

    if (a > sessionAngleMax)
      sessionAngleMax = a;

    sessionAngleCount++;

    if ((uint32_t)(now - lastCsvMs) >=
        (rawLogEnabled ? 100UL : 50UL)) {

      lastCsvMs = now;

      printSampleCsv(now);
    }
  }
}

// =====================================
// SESSION CONTROL / AUTOMATIC TIMER
// =====================================

int scenarioIndex(const char* id) {

  for (int i = 0; i < 7; i++) {

    if (strcmp(id, scenarioPlans[i].id) == 0)
      return i;
  }

  return -1;
}

const ScenarioPlan* currentPlan() {

  int idx = scenarioIndex(scenarioId);

  return (idx >= 0)
    ? &scenarioPlans[idx]
    : nullptr;
}

bool setMetadata(
  const String &p,
  const String &s,
  const String &t
) {

  if (sessionActive) {

    Serial.println("CANNOT CHANGE META DURING SESSION");

    return false;
  }

  if (p.length() < 1 ||
      p.length() > 7 ||
      s.length() != 2 ||
      t.length() != 2 ||
      p.indexOf(',') >= 0 ||
      p.indexOf(' ') >= 0 ||
      (s[0] != 'S' || s[1] < '0' || s[1] > '6') ||
      (t[0] != 'T' || t[1] < '0' || t[1] > '9')) {

    Serial.println("META FORMAT: META P01 S0 T1");

    return false;
  }

  snprintf(
    participantId,
    sizeof(participantId),
    "%s",
    p.c_str()
  );

  snprintf(
    scenarioId,
    sizeof(scenarioId),
    "%s",
    s.c_str()
  );

  snprintf(
    trialId,
    sizeof(trialId),
    "%s",
    t.c_str()
  );

  Serial.printf(
    "META SET: %s,%s,%s\n",
    participantId,
    scenarioId,
    trialId
  );

  return true;
}

void startSession() {

  if (sessionActive) {

    Serial.println("SESSION ALREADY RUNNING");

    return;
  }

  if (!zeroReady || !rollZeroReady) {

    Serial.println(
      "CALIBRATION REQUIRED: sit neutral and send z"
    );

    return;
  }

  if (!sensorsHealthy) {

    Serial.println("SENSOR ERROR: cannot start");

    return;
  }

  const ScenarioPlan *plan = currentPlan();

  if (!plan) {

    Serial.println("INVALID SCENARIO");

    return;
  }

  sessionActive = true;

  scenarioStepIndex = 0;

  sessionStartMs =
    stepStartMs = millis();

  lastStateAccountingMs = sessionStartMs;

  lastCsvMs = 0;

  sessionSamplesStart = sampleCount;
  sessionErrorsStart = readErrors;

  stateDurationMs[0] = 0;
  stateDurationMs[1] = 0;
  stateDurationMs[2] = 0;

  sessionAngleSum = 0;
  sessionAngleSqSum = 0;
  sessionAngleMax = 0;

  sessionAngleCount = 0;

  Serial.printf(
    "SESSION_START,%lu,%s,%s,%s,%s,%u,%s,%lu\n",
    (unsigned long)sessionStartMs,
    participantId,
    scenarioId,
    trialId,
    plan->id,
    1,
    plan->steps[0].label,
    (unsigned long)plan->steps[0].durationMs
  );

  printCsvHeader();
}

void finishSession(const char* reason) {

  if (!sessionActive)
    return;

  uint32_t now = millis();

  accountRiskDuration(now);

  sessionActive = false;

  float mean =
    sessionAngleCount
    ? sessionAngleSum / sessionAngleCount
    : 0;

  float variance =
    sessionAngleCount
    ? sessionAngleSqSum / sessionAngleCount - mean * mean
    : 0;

  if (variance < 0)
    variance = 0;

  float sd = sqrtf(variance);

  Serial.println(
    "SUMMARY_FIELDS,participant,scenario,trial,reason,total_ms,samples,read_errors,acceptable_ms,warning_ms,critical_ms,mean_abs_trunk_deg,std_abs_trunk_deg,max_abs_trunk_deg"
  );

  Serial.printf(
    "SESSION_SUMMARY,%s,%s,%s,%s,%lu,%lu,%lu,%lu,%lu,%lu,%.3f,%.3f,%.3f\n",
    participantId,
    scenarioId,
    trialId,
    reason,
    (unsigned long)(now - sessionStartMs),
    (unsigned long)(sampleCount - sessionSamplesStart),
    (unsigned long)(readErrors - sessionErrorsStart),
    (unsigned long)stateDurationMs[ACCEPTABLE],
    (unsigned long)stateDurationMs[WARNING],
    (unsigned long)stateDurationMs[CRITICAL],
    mean,
    sd,
    sessionAngleMax
  );

  completedSessions++;
}

void tickSessionTimer() {

  if (!sessionActive)
    return;

  const ScenarioPlan *plan = currentPlan();

  if (!plan) {

    finishSession("INVALID_PLAN");

    return;
  }

  uint32_t now = millis();

  uint32_t duration =
    plan->steps[scenarioStepIndex].durationMs;

  if ((uint32_t)(now - stepStartMs) < duration)
    return;

  Serial.printf(
    "STEP_END,%lu,%s,%s,%s,%u,%s\n",
    (unsigned long)now,
    participantId,
    scenarioId,
    trialId,
    scenarioStepIndex + 1,
    plan->steps[scenarioStepIndex].label
  );

  scenarioStepIndex++;

  if (scenarioStepIndex >= plan->count) {

    finishSession("AUTO_COMPLETE");

    return;
  }

  stepStartMs = now;

  Serial.printf(
    "STEP_START,%lu,%s,%s,%s,%u,%s,%lu\n",
    (unsigned long)now,
    participantId,
    scenarioId,
    trialId,
    scenarioStepIndex + 1,
    plan->steps[scenarioStepIndex].label,
    (unsigned long)plan->steps[scenarioStepIndex].durationMs
  );
}

// =====================================
// WEB DASHBOARD
// =====================================

const char HTML[] PROGMEM = R"HTML(
<!DOCTYPE html>
<html lang="en">

<head>

<meta charset="UTF-8">

<meta name="viewport"
content="width=device-width,initial-scale=1">

<title>PBL6 Posture Dashboard</title>

<style>

* {
  box-sizing:border-box
}

body {
  margin:0;
  font-family:Arial,sans-serif;
  background:#101827;
  color:#edf2fb;
}

main {
  max-width:950px;
  margin:auto;
  padding:18px
}

h1 {
  font-size:25px;
  margin:6px 0
}

small,.muted {
  color:#a7b5c9
}

.top {
  display:flex;
  justify-content:space-between;
  align-items:center;
  gap:12px;
  flex-wrap:wrap
}

.panel {
  background:#1b293c;
  border:1px solid #304359;
  padding:18px;
  border-radius:14px;
  margin-top:15px
}

.status {
  text-align:center;
  border-radius:12px;
  padding:23px 12px;
  background:#176447
}

.status.warning {
  background:#956518
}

.status.critical {
  background:#a93239
}

.status.error {
  background:#555b68
}

.status h2 {
  font-size:32px;
  margin:4px 0
}

.grid {
  display:grid;
  grid-template-columns:repeat(3,1fr);
  gap:12px;
  margin-top:15px
}

.sensor {
  background:#1b293c;
  border:1px solid #304359;
  border-radius:12px;
  padding:16px
}

.sensor strong {
  font-size:27px;
  display:block;
  margin-top:9px
}

.metrics {
  display:grid;
  grid-template-columns:repeat(3,1fr);
  gap:12px
}

.metric {
  background:#24344a;
  border-radius:10px;
  padding:12px
}

.metric b {
  display:block;
  margin-top:7px
}

table {
  width:100%;
  border-collapse:collapse
}

td,th {
  text-align:left;
  padding:9px;
  border-bottom:1px solid #34465a;
  font-size:13px
}

#connection {
  font-weight:bold
}

input,select {
  width:100%;
  margin-top:6px;
  padding:8px;
  border-radius:6px;
  border:1px solid #52647a;
  background:#101827;
  color:#fff
}

button {
  background:#354963;
  color:white;
  border:0;
  border-radius:7px;
  padding:8px 12px;
  cursor:pointer
}

@media(max-width:600px) {

  .grid {
    grid-template-columns:repeat(2,1fr)
  }

  .metrics {
    grid-template-columns:repeat(2,1fr)
  }

  h1 {
    font-size:21px
  }
}

</style>

</head>

<body>

<main>

  <div class="top">

    <div>

      <small>ESP32 / TCA9548A / 6 IMUs</small>

      <h1>PBL6 Posture Monitoring</h1>

    </div>

    <div id="connection">Connecting...</div>

  </div>

  <section class="panel">

    <h3>Timed Test Control</h3>

    <div class="metrics">

      <div class="metric">
        Participant
        <input id="participant" value="P01" maxlength="7">
      </div>

      <div class="metric">
        Scenario
        <select id="scenario">
          <option>S0</option>
          <option>S1</option>
          <option>S2</option>
          <option>S3</option>
          <option>S4</option>
          <option>S5</option>
          <option>S6</option>
        </select>
      </div>

      <div class="metric">
        Trial
        <input id="trial" value="T1" maxlength="3">
      </div>

    </div>

    <p>
      <button onclick="startTest()">START TEST</button>
      <button onclick="stopTest()">STOP</button>
    </p>

    <div class="metrics">

      <div class="metric">
        Session
        <b id="sessionState">IDLE</b>
      </div>

      <div class="metric">
        Current step
        <b id="stepLabel">--</b>
      </div>

      <div class="metric">
        Time remaining
        <b id="remaining">--</b>
      </div>

      <div class="metric">
        Elapsed
        <b id="elapsed">--</b>
      </div>

      <div class="metric">
        Participant / Scenario / Trial
        <b id="meta">--</b>
      </div>

      <div class="metric">
        Current region risk
        <b id="regions">--</b>
      </div>

    </div>

    <p class="muted">
      S1: 10 s x 3 angles;
      S3: 10 s each side;
      S5: 30 s near + 30 s far;
      S6: 2 s, 3 s, 6 s.
      Timer advances automatically.
    </p>

  </section>

  <section id="status" class="status error">

    <h2 id="state">CONNECTING</h2>

    <div id="description">Waiting for ESP32</div>

  </section>

  <div class="grid" id="sensors"></div>

  <section class="panel">

    <h3>System Information</h3>

    <div class="metrics">

      <div class="metric">
        Trunk angle
        <b id="bend">--</b>
      </div>

      <div class="metric">
        Warning hold
        <b id="hold">--</b>
      </div>

      <div class="metric">
        Software alert
        <b id="alert">--</b>
      </div>

      <div class="metric">
        Sampling count
        <b id="samples">--</b>
      </div>

      <div class="metric">
        Read errors
        <b id="errors">--</b>
      </div>

      <div class="metric">
        Battery
        <b>Not available</b>
      </div>

      <div class="metric">
        Wi-Fi clients
        <b id="clients">--</b>
      </div>

      <div class="metric">
        Posture zero
        <b id="zero">--</b>
      </div>

      <div class="metric">
        Uptime
        <b id="uptime">--</b>
      </div>

    </div>

  </section>

  <section class="panel">

    <div class="top">

      <h3>State History (This Browser Session)</h3>

      <button onclick="clearHistory()">Clear</button>

    </div>

    <table>

      <thead>

        <tr>
          <th>ESP32 time</th>
          <th>State</th>
          <th>Angle</th>
          <th>Alert</th>
        </tr>

      </thead>

      <tbody id="history"></tbody>

    </table>

    <p class="muted">
      History is temporary and resets when the page reloads.
    </p>

  </section>

</main>

<script>

const labels = [
  "Upper back",
  "Left upper arm",
  "Left forearm",
  "Right upper arm",
  "Right forearm",
  "Hip"
];

let lastKey = "";
let history = [];

const $ = id => document.getElementById(id);

$("sensors").innerHTML = labels.map((name,i) =>

  `<div class="sensor">
    <small>MPU${i+1} - ${name}</small>
    <strong id="a${i}">--</strong>
  </div>`

).join("");

function clearHistory() {

  history = [];

  $("history").innerHTML = "";
}

function renderHistory() {

  $("history").innerHTML =

    history.slice().reverse().map(x =>

      `<tr>
        <td>${x.t}</td>
        <td>${x.state}</td>
        <td>${x.angle}</td>
        <td>${x.alert}</td>
      </tr>`

    ).join("");
}

function showOffline() {

  $("connection").textContent = "Disconnected";

  $("connection").style.color = "#f8a3a3";

  $("status").className = "status error";

  $("state").textContent = "OFFLINE";

  $("description").textContent =
    "No response from ESP32";
}

async function startTest() {

  const q = new URLSearchParams({
    p:$('participant').value,
    s:$('scenario').value,
    t:$('trial').value
  });

  const r = await fetch(
    '/start?' + q.toString(),
    {cache:'no-store'}
  );

  alert(await r.text());
}

async function stopTest() {

  const r = await fetch(
    '/stop',
    {cache:'no-store'}
  );

  alert(await r.text());
}

async function refresh() {

  try {

    const response = await fetch(
      "/data?ts=" + Date.now(),
      {cache:"no-store"}
    );

    if (!response.ok)
      throw new Error("HTTP error");

    const d = await response.json();

    $("connection").textContent = "Connected";

    $("connection").style.color = "#79e4b8";

    let state = d.state;

    if (!d.healthy)
      state = "SENSOR ERROR";

    else if (!d.zeroReady)
      state = "NOT CALIBRATED";

    $("status").className =
      "status " +
      (
        state === "WARNING" ? "warning" :
        state === "CRITICAL" ? "critical" :
        state === "ACCEPTABLE" ? "" :
        "error"
      );

    $("state").textContent = state;

    $("description").textContent =
      state === "WARNING"
        ? "Warning threshold / 4 s evaluation"
        : state === "CRITICAL"
        ? "Critical risk - immediate software alert"
        : state === "ACCEPTABLE"
        ? "Posture within acceptable range"
        : "Check sensor or zero calibration";

    d.angles.forEach((v,i) => {

      $("a"+i).textContent =
        v === null ? "--" : v.toFixed(2)+"°";
    });

    $("bend").textContent =
      d.bend === null ? "--" : d.bend.toFixed(2)+"°";

    $("hold").textContent =
      (d.holdMs/1000).toFixed(2)+" s";

    $("alert").textContent =
      d.alert ? "ON" : "OFF";

    $("samples").textContent = d.samples;
    $("errors").textContent = d.errors;
    $("clients").textContent = d.clients;

    $("zero").textContent =
      d.zeroReady ? "READY" : "NOT SET";

    $("uptime").textContent =
      (d.uptimeMs/1000).toFixed(0)+" s";

    $('sessionState').textContent =
      d.sessionActive ? 'RUNNING' : 'IDLE';

    $('stepLabel').textContent =
      d.stepLabel || '--';

    $('remaining').textContent =
      d.sessionActive
        ? (d.remainingMs/1000).toFixed(1)+' s'
        : '--';

    $('elapsed').textContent =
      d.sessionActive
        ? (d.elapsedMs/1000).toFixed(1)+' s'
        : '--';

    $('meta').textContent =
      d.participant+'/'+d.scenario+'/'+d.trial;

    $('regions').textContent =
      'Trunk '+d.trunkRisk+
      ' | Left '+d.leftRisk+
      ' | Right '+d.rightRisk+
      ' | Lateral '+d.lateralRisk;

    if (d.scenario)
      $('scenario').value = d.scenario;

    if (d.participant)
      $('participant').value = d.participant;

    if (d.trial)
      $('trial').value = d.trial;

    const key = state+"|"+d.alert;

    if (key !== lastKey) {

      history.push({

        t:(d.uptimeMs/1000).toFixed(1)+" s",

        state:state,

        angle:d.bend === null
          ? "--"
          : d.bend.toFixed(2)+"°",

        alert:d.alert ? "ON" : "OFF"
      });

      if (history.length > 50)
        history.shift();

      renderHistory();

      lastKey = key;
    }

  }

  catch(e) {

    showOffline();
  }
}

refresh();

setInterval(refresh,1000);

</script>

</body>

</html>
)HTML";

// =====================================
// JSON API
// =====================================

void handleData() {

  String json;

  json.reserve(1500);

  bool healthy =
    sensorsHealthy &&
    (uint32_t)(millis() - lastDataMs) < 500;

  uint32_t now = millis();

  const ScenarioPlan *plan = currentPlan();

  uint32_t elapsed =
    sessionActive ? now - stepStartMs : 0;

  uint32_t duration =
    (plan && scenarioStepIndex < plan->count)
    ? plan->steps[scenarioStepIndex].durationMs
    : 0;

  uint32_t remaining =
    sessionActive && elapsed < duration
    ? duration - elapsed
    : 0;

  uint32_t totalElapsed =
    sessionActive ? now - sessionStartMs : 0;

  json += "{\"healthy\":";
  json += healthy ? "true" : "false";

  json += ",\"zeroReady\":";
  json += (zeroReady && rollZeroReady) ? "true" : "false";

  json += ",\"state\":\"";
  json += riskText(risk);
  json += "\"";

  json += ",\"alert\":";
  json += (healthy && zeroReady && alertOn) ? "true" : "false";

  json += ",\"angles\":[";

  for (int i = 0; i < N; i++) {

    if (i) json += ",";

    if (healthy && zeroReady)
      json += String(angles[i], 2);
    else
      json += "null";
  }

  json += "],\"rolls\":[";

  for (int i = 0; i < N; i++) {

    if (i) json += ",";

    if (healthy && rollZeroReady)
      json += String(rollAngles[i], 2);
    else
      json += "null";
  }

  json += "]";

  json += ",\"bend\":";

  json += (healthy && zeroReady)
    ? String(trunkFlex, 2)
    : "null";

  uint32_t hold =
    (healthy && zeroReady && risk == WARNING)
    ? now - warningStart
    : 0;

  json += ",\"holdMs\":" + String(hold);

  json += ",\"trunkRisk\":\"" +
          String(riskText(trunkRisk)) + "\"";

  json += ",\"lateralRisk\":\"" +
          String(riskText(lateralRisk)) + "\"";

  json += ",\"leftRisk\":\"" +
          String(riskText(leftArmRisk)) + "\"";

  json += ",\"rightRisk\":\"" +
          String(riskText(rightArmRisk)) + "\"";

  json += ",\"trunkLateral\":" + String(trunkLateral, 2);
  json += ",\"leftArm\":" + String(leftArmMetric, 2);
  json += ",\"rightArm\":" + String(rightArmMetric, 2);

  json += ",\"samples\":" + String(sampleCount);
  json += ",\"errors\":" + String(readErrors);

  json += ",\"clients\":" +
          String(WiFi.softAPgetStationNum());

  json += ",\"uptimeMs\":" + String(now);

  json += ",\"sessionActive\":";
  json += sessionActive ? "true" : "false";

  json += ",\"participant\":\"";
  json += participantId;
  json += "\"";

  json += ",\"scenario\":\"";
  json += scenarioId;
  json += "\"";

  json += ",\"trial\":\"";
  json += trialId;
  json += "\"";

  json += ",\"stepLabel\":\"";

  if (sessionActive && plan &&
      scenarioStepIndex < plan->count) {

    json += plan->steps[scenarioStepIndex].label;
  }

  json += "\"";

  json += ",\"remainingMs\":" + String(remaining);
  json += ",\"elapsedMs\":" + String(totalElapsed);

  json += "}";

  web.sendHeader("Cache-Control", "no-store");

  web.send(
    200,
    "application/json",
    json
  );
}

void handleStart() {

  if (sessionActive) {

    web.send(
      409,
      "text/plain",
      "Session already running"
    );

    return;
  }

  if (web.hasArg("p") &&
      web.hasArg("s") &&
      web.hasArg("t")) {

    if (!setMetadata(
          web.arg("p"),
          web.arg("s"),
          web.arg("t"))) {

      web.send(
        400,
        "text/plain",
        "Invalid participant/scenario/trial"
      );

      return;
    }
  }

  startSession();

  web.send(
    sessionActive ? 200 : 400,
    "text/plain",
    sessionActive
      ? "Started"
      : "Could not start; check calibration/sensors/metadata"
  );
}

void handleStop() {

  if (!sessionActive) {

    web.send(
      200,
      "text/plain",
      "No active session"
    );

    return;
  }

  finishSession("MANUAL_STOP");

  web.send(
    200,
    "text/plain",
    "Stopped"
  );
}

// =====================================
// SETUP
// =====================================

void setup() {

  Serial.begin(115200);

  delay(1500);

  Wire.begin(SDA_PIN, SCL_PIN);

  Wire.setClock(100000);

  Wire.setTimeOut(100);

  Serial.println();

  Serial.println("==============================");

  Serial.println("PBL6 - POSTURE MONITORING");

  Serial.println("ESP32 + TCA9548A + 6 MPU6050");

  Serial.println("==============================");

  // Initialize six MPU6050
  int success = 0;

  for (int i = 0; i < N; i++) {

    for (int attempt = 0; attempt < 3; attempt++) {

      if (initMPU(i)) {

        sensorOK[i] = true;

        success++;

        break;
      }

      delay(200);
    }
  }

  Serial.printf(
    "INITIALIZED: %d/6\n",
    success
  );

  // NVS
  nvsReady = prefs.begin(
    "pbl6posture",
    false
  );

  loadZero();

  // Gyroscope calibration
  Serial.println("KEEP ALL SENSORS STILL");

  delay(2000);

  calibrateGyro();

  // Wi-Fi Access Point
  WiFi.mode(WIFI_AP);

  bool apOK = WiFi.softAP(
    WIFI_NAME,
    WIFI_PASS
  );

  Serial.printf(
    "AP START: %s\n",
    apOK ? "OK" : "FAIL"
  );

  Serial.print("IP: ");

  Serial.println(WiFi.softAPIP());

  // Web server
  web.on("/", HTTP_GET, []() {

    web.send_P(
      200,
      "text/html",
      HTML
    );
  });

  web.on("/data", HTTP_GET, handleData);
  web.on("/start", HTTP_GET, handleStart);
  web.on("/stop", HTTP_GET, handleStop);

  web.onNotFound([]() {

    web.send(
      404,
      "text/plain",
      "Not found"
    );
  });

  web.begin();

  lastSampleUs = micros();

  lastPrintMs = millis();

  Serial.println();

  Serial.println("==============================");

  Serial.println("SYSTEM READY");

  Serial.println("SERIAL COMMANDS:");

  Serial.println("z = NEUTRAL CALIBRATION (pitch + roll)");
  Serial.println("p = STATUS");
  Serial.println("META P01 S0 T1 / START / STOP / HELP");

  Serial.println("==============================");

  if (!zeroReady || !rollZeroReady) {

    Serial.println("WARNING: POSTURE NOT CALIBRATED");

    Serial.println(
      "Wear sensors, sit neutral, send z (required after this firmware update)"
    );
  }
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {

  web.handleClient();

  // -----------------------------------
  // SERIAL COMMANDS
  // -----------------------------------

  static String serialLine;

  while (Serial.available()) {

    char c = (char)Serial.read();

    if (c == '\r')
      continue;

    if (c == '\n') {

      serialLine.trim();

      if (serialLine.length()) {

        String upper = serialLine;

        upper.toUpperCase();

        if (upper == "Z") {

          calibrateZero();
        }

        else if (upper == "P") {

          Serial.printf(
            "STATE=%s ALERT=%s TRUNK=%.2f LAT=%.2f LEFT=%.2f RIGHT=%.2f SAMPLES=%lu ERRORS=%lu ZERO=%s\n",
            riskText(risk),
            alertOn ? "ON" : "OFF",
            trunkFlex,
            trunkLateral,
            leftArmMetric,
            rightArmMetric,
            (unsigned long)sampleCount,
            (unsigned long)readErrors,
            zeroReady && rollZeroReady ? "YES" : "NO"
          );
        }

        else if (upper == "START") {

          startSession();
        }

        else if (upper == "STOP") {

          finishSession("MANUAL_STOP");
        }

        else if (upper == "HELP") {

          Serial.println(
            "COMMANDS: z | p | START | STOP | META P01 S0 T1 | RAW ON | RAW OFF"
          );

          Serial.println(
            "SCENARIOS: S0=60s; S1=10s x 3; S2=15s; S3=10s x 2; S4=90s; S5=30s x 2; S6=2s+3s+6s"
          );
        }

        else if (upper.startsWith("META ")) {

          int a = serialLine.indexOf(' ');
          int b = serialLine.indexOf(' ', a + 1);
          int cpos = serialLine.indexOf(' ', b + 1);

          if (a > 0 && b > a && cpos > b) {

            setMetadata(
              serialLine.substring(a + 1, b),
              serialLine.substring(b + 1, cpos),
              serialLine.substring(cpos + 1)
            );

          } else {

            Serial.println("META FORMAT: META P01 S0 T1");
          }
        }

        else if (upper == "RAW ON") {

          rawLogEnabled = true;

          Serial.println(
            "RAW LOG ON - switch Serial Monitor to 460800 baud now."
          );

          delay(150);

          Serial.updateBaudRate(460800);
        }

        else if (upper == "RAW OFF") {

          rawLogEnabled = false;

          Serial.println(
            "RAW LOG OFF - switching Serial Monitor back to 115200 baud."
          );

          delay(150);

          Serial.updateBaudRate(115200);
        }

        else {

          Serial.println("Unknown command. Send HELP.");
        }
      }

      serialLine = "";

    } else if (serialLine.length() < 100) {

      serialLine += c;
    }
  }

  // -----------------------------------
  // SENSOR SAMPLING: 20 Hz
  // -----------------------------------

  uint32_t now = micros();

  if ((uint32_t)(now - lastSampleUs) >= 50000UL) {

    lastSampleUs += 50000UL;

    if ((uint32_t)(micros() - lastSampleUs) >= 50000UL) {

      lastSampleUs = micros();
    }

    sampleAll();
  }

  // -----------------------------------
  // AUTOMATIC SCENARIO TIMER
  // -----------------------------------

  tickSessionTimer();

  // -----------------------------------
  // SERIAL SYSTEM STATUS
  // -----------------------------------

  if ((uint32_t)(millis() - lastPrintMs) >= 5000UL) {

    lastPrintMs = millis();

    Serial.printf(
      "WEB CLIENTS=%d RATE SAMPLES=%lu STATE=%s\n",
      WiFi.softAPgetStationNum(),
      (unsigned long)sampleCount,
      riskText(risk)
    );
  }

  delay(1);
}
