#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ========================================
// PBL6 - PM-IT-03 SENSOR SAMPLING RATE
// ESP32 + TCA9548A + 6 MPU
// ========================================

#define SDA_PIN 21
#define SCL_PIN 22

#define TCA_ADDR 0x70
#define MPU_ADDR 0x68
#define NUM_MPU 6

#define G0 9.80665f
#define RAD2DEG 57.2957795f

#define GYRO_SAMPLES 300

const char* sensorName[NUM_MPU] = {
  "LUNG TREN",
  "CANH TAY TRAI",
  "CANG TAY TRAI",
  "CANH TAY PHAI",
  "CANG TAY PHAI",
  "HONG"
};

// ========================================
// KEEP THE PREVIOUS ACCEL CALIBRATION
// DO NOT CHANGE THESE VALUES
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

// ========================================
// DATA STRUCTURES
// ========================================

struct MPUData {
  float a[3];
  float g[3];
};

struct SensorResult {
  float a[3];
  float g[3];

  float magnitude;
  float roll;
  float pitch;
};

struct TestStats {
  uint32_t attempts;
  uint32_t complete;
  uint32_t failedSets;
  uint32_t i2cErrors;
  uint32_t missedSlots;

  uint32_t firstTimestamp;
  uint32_t lastTimestamp;

  uint32_t maxReadUs;

  uint32_t telemetryRequests;
  uint32_t maxWiFiClients;
};

// ========================================
// GLOBAL VARIABLES
// ========================================

bool mpuReady[NUM_MPU] = {};
bool gyroReady[NUM_MPU] = {};

float gyroOffset[NUM_MPU][3] = {};

SensorResult latest[NUM_MPU] = {};
bool latestValid = false;

TestStats stats = {};

uint8_t testMode = 0;

uint32_t testStartMs = 0;
uint32_t testDurationMs = 0;

uint32_t periodUs = 100000;
uint32_t nextSampleUs = 0;

bool wifiStarted = false;

WebServer server(80);

const char* AP_NAME = "PBL6_IMU_TEST";
const char* AP_PASSWORD = "pbl6test";

// ========================================
// SIMPLE WI-FI TELEMETRY PAGE
// ========================================

const char DASHBOARD[] = R"HTML(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport"
      content="width=device-width,initial-scale=1">
<title>PBL6 IMU Telemetry</title>
</head>
<body style="font-family:Arial;padding:15px">
<h2>PBL6 - 6 IMU Telemetry</h2>
<p>ESP32 real-time sensor data</p>
<pre id="data">Connecting...</pre>
<script>
async function update() {
  try {
    const response = await fetch(
      '/data',
      {cache:'no-store'}
    );

    const value = await response.json();

    document.getElementById('data').textContent =
      JSON.stringify(value, null, 2);
  }
  catch (e) {
    document.getElementById('data').textContent =
      'Telemetry connection error';
  }
}

setInterval(update, 1000);
update();
</script>
</body>
</html>
)HTML";

// ========================================
// I2C MULTIPLEXER
// ========================================

bool selectTCA(uint8_t ch) {
  if (ch >= 8) return false;

  Wire.beginTransmission(TCA_ADDR);
  Wire.write((uint8_t)(1U << ch));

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
// INITIALIZE MPU
// ========================================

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

  // Accept IDs previously observed
  if (id != 0x68 &&
      id != 0x70 &&
      id != 0x74) {
    Serial.println("WARNING: UNKNOWN IMU ID");
  }

  // Wake up
  if (!writeRegister(0x6B, 0x00))
    return false;

  delay(100);

  // Digital low-pass filter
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

// ========================================
// READ SENSOR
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

  for (int i = 0; i < 14; i++) {
    b[i] = (uint8_t)Wire.read();
  }

  for (int j = 0; j < 3; j++) {
    int p = j * 2;

    int16_t rawA = (int16_t)(
      ((uint16_t)b[p] << 8) |
      b[p + 1]
    );

    p = 8 + j * 2;

    int16_t rawG = (int16_t)(
      ((uint16_t)b[p] << 8) |
      b[p + 1]
    );

    d.a[j] = rawA * (G0 / 16384.0f);
    d.g[j] = rawG / 131.0f;
  }

  return true;
}

// ========================================
// APPLY THE EXISTING CALIBRATION
// ========================================

void correctData(
  uint8_t ch,
  const MPUData &raw,
  SensorResult &result
) {
  for (int j = 0; j < 3; j++) {
    result.a[j] =
      (raw.a[j] - accBias[ch][j])
      * accScale[ch][j];

    result.g[j] = raw.g[j];

    if (gyroReady[ch]) {
      result.g[j] -= gyroOffset[ch][j];
    }
  }

  float ax = result.a[0];
  float ay = result.a[1];
  float az = result.a[2];

  result.magnitude =
    sqrtf(ax*ax + ay*ay + az*az);

  result.roll =
    atan2f(ay, az) * RAD2DEG;

  result.pitch =
    atan2f(
      -ax,
      sqrtf(ay*ay + az*az)
    ) * RAD2DEG;
}

// ========================================
// GYROSCOPE OFFSET CALIBRATION
// SAME METHOD AS PREVIOUS CODE
// ========================================

void calibrateGyro() {
  double sum[NUM_MPU][3] = {};
  double sumSq[NUM_MPU][3] = {};

  int valid[NUM_MPU] = {};

  for (int i = 0; i < NUM_MPU; i++) {
    gyroReady[i] = false;
  }

  Serial.println();
  Serial.println("GYRO CALIBRATION START");
  Serial.println("DO NOT MOVE THE PLATE!");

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

  int success = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    Serial.printf(
      "\nMPU%d VALID=%d/300\n",
      i + 1, valid[i]
    );

    if (valid[i] < 285) {
      Serial.println("GYRO CAL FAILED");
      continue;
    }

    bool stable = true;

    for (int j = 0; j < 3; j++) {
      double mean =
        sum[i][j] / valid[i];

      double variance =
        sumSq[i][j] / valid[i] -
        mean * mean;

      if (variance < 0)
        variance = 0;

      float sd = sqrtf((float)variance);

      gyroOffset[i][j] = (float)mean;

      Serial.printf(
        "Axis %c OFFSET=%+.4f SD=%.4f\n",
        'X' + j,
        gyroOffset[i][j],
        sd
      );

      if (sd > 0.80f)
        stable = false;
    }

    gyroReady[i] = stable;

    if (stable) success++;

    Serial.println(
      stable ? "GYRO CAL OK" :
               "GYRO CAL UNSTABLE"
    );
  }

  Serial.printf(
    "\nGYRO CAL SUCCESS: %d/6\n",
    success
  );
}

// ========================================
// READ A COMPLETE SET OF 6 MPUS
// ========================================

void sampleAllSensors() {
  MPUData raw[NUM_MPU];
  SensorResult corrected[NUM_MPU];

  uint32_t beginUs = micros();

  stats.attempts++;

  bool allOK = true;

  for (int i = 0; i < NUM_MPU; i++) {
    if (!readMPU(i, raw[i])) {
      stats.i2cErrors++;
      allOK = false;
      continue;
    }

    correctData(i, raw[i], corrected[i]);
  }

  uint32_t timestamp = micros();
  uint32_t readTimeUs = timestamp - beginUs;

  if (readTimeUs > stats.maxReadUs)
    stats.maxReadUs = readTimeUs;

  if (!allOK) {
    stats.failedSets++;

    Serial.printf(
      "ERROR,MODE=%d,AT=%lu\n",
      testMode,
      (unsigned long)timestamp
    );

    return;
  }

  stats.complete++;

  if (stats.complete == 1) {
    stats.firstTimestamp = timestamp;
  }

  stats.lastTimestamp = timestamp;

  for (int i = 0; i < NUM_MPU; i++) {
    latest[i] = corrected[i];
  }

  latestValid = true;

  // Timestamp for EVERY complete 6-MPU set
  // Format: SET,MODE,SEQ,TIMESTAMP_US

  Serial.printf(
    "SET,%d,%lu,%lu\n",
    testMode,
    (unsigned long)stats.complete,
    (unsigned long)timestamp
  );
}

// ========================================
// WI-FI JSON TELEMETRY
// ========================================

void handleData() {
  if (testMode == 3) {
    stats.telemetryRequests++;
  }

  String json;
  json.reserve(1100);

  json = "{\"testMode\":";
  json += String(testMode);

  json += ",\"completeSets\":";
  json += String(stats.complete);

  json += ",\"sensors\":[";

  for (int i = 0; i < NUM_MPU; i++) {
    if (i > 0) json += ",";

    json += "{\"id\":";
    json += String(i + 1);

    json += ",\"mag\":";
    json += String(latest[i].magnitude, 3);

    json += ",\"roll\":";
    json += String(latest[i].roll, 2);

    json += ",\"pitch\":";
    json += String(latest[i].pitch, 2);

    json += ",\"gx\":";
    json += String(latest[i].g[0], 3);

    json += ",\"gy\":";
    json += String(latest[i].g[1], 3);

    json += ",\"gz\":";
    json += String(latest[i].g[2], 3);

    json += "}";
  }

  json += "]}";

  server.send(
    200,
    "application/json",
    json
  );
}

// ========================================
// START WI-FI ACCESS POINT
// ========================================

bool startWiFi() {
  if (wifiStarted)
    return true;

  Serial.println();
  Serial.println("STARTING WI-FI ACCESS POINT...");

  WiFi.mode(WIFI_AP);

  if (!WiFi.softAP(AP_NAME, AP_PASSWORD)) {
    Serial.println("WI-FI AP FAILED");
    return false;
  }

  server.on("/", HTTP_GET, []() {
    server.send_P(
      200,
      "text/html",
      DASHBOARD
    );
  });

  server.on("/data", HTTP_GET, handleData);

  server.begin();
  wifiStarted = true;

  Serial.println("WI-FI AP READY");
  Serial.printf("SSID: %s\n", AP_NAME);
  Serial.printf("PASSWORD: %s\n", AP_PASSWORD);
  Serial.print("DASHBOARD: http://");
  Serial.println(WiFi.softAPIP());

  return true;
}

// ========================================
// START PM-IT-03 TEST
// ========================================

void startTest(uint8_t mode) {
  if (testMode != 0) {
    Serial.println("TEST ALREADY RUNNING");
    return;
  }

  for (int i = 0; i < NUM_MPU; i++) {
    if (!mpuReady[i]) {
      Serial.printf(
        "MPU%d NOT READY\n", i + 1
      );
      return;
    }
  }

  if (mode == 3) {
    if (!wifiStarted) {
      Serial.println("SEND w TO START WI-FI FIRST");
      return;
    }

    if (WiFi.softAPgetStationNum() == 0) {
      Serial.println(
        "CONNECT A PHONE OR LAPTOP TO THE AP FIRST"
      );
      return;
    }
  }

  stats = TestStats{};

  testMode = mode;

  if (mode == 1) {
    periodUs = 100000;
    testDurationMs = 60000;
  }
  else if (mode == 2) {
    periodUs = 50000;
    testDurationMs = 60000;
  }
  else {
    periodUs = 50000;
    testDurationMs = 300000;
  }

  testStartMs = millis();
  nextSampleUs = micros();

  Serial.println();
  Serial.println("==============================");

  Serial.printf(
    "PM-IT-03 STEP %d STARTED\n",
    mode
  );

  Serial.printf(
    "TARGET RATE: %d Hz\n",
    (mode == 1) ? 10 : 20
  );

  Serial.printf(
    "DURATION: %lu seconds\n",
    (unsigned long)(testDurationMs / 1000)
  );

  Serial.println("TIMESTAMP LOG START");
  Serial.println("==============================");
}

// ========================================
// TEST REPORT
// ========================================

void finishTest() {
  uint8_t finishedMode = testMode;

  uint32_t elapsedMs =
    millis() - testStartMs;

  float measuredHz = 0.0f;
  float timestampHz = 0.0f;

  if (elapsedMs > 0) {
    measuredHz =
      stats.complete * 1000.0f /
      elapsedMs;
  }

  if (stats.complete >= 2) {
    uint32_t spanUs =
      stats.lastTimestamp -
      stats.firstTimestamp;

    if (spanUs > 0) {
      timestampHz =
        (stats.complete - 1) *
        1000000.0f / spanUs;
    }
  }

  bool rateOK = false;

  if (finishedMode == 1) {
    rateOK =
      measuredHz >= 9.0f &&
      measuredHz <= 11.0f;
  }
  else if (finishedMode == 2) {
    rateOK =
      measuredHz >= 18.0f &&
      measuredHz <= 22.0f;
  }
  else {
    rateOK =
      measuredHz >= 10.0f &&
      measuredHz <= 20.05f;
  }

  bool dataOK =
    stats.i2cErrors == 0 &&
    stats.failedSets == 0 &&
    stats.missedSlots == 0;

  bool wifiOK = true;

  if (finishedMode == 3) {
    // Require actual telemetry traffic
    // during the 5-minute run.
    wifiOK =
      stats.telemetryRequests >= 120;
  }

  bool pass = rateOK && dataOK && wifiOK;

  testMode = 0;

  Serial.println();
  Serial.println("================================");
  Serial.printf(
    " PM-IT-03 STEP %d REPORT\n",
    finishedMode
  );
  Serial.println("================================");

  Serial.printf(
    "Elapsed: %.2f s\n",
    elapsedMs / 1000.0f
  );

  Serial.printf(
    "Complete 6-MPU sets: %lu\n",
    (unsigned long)stats.complete
  );

  Serial.printf(
    "Attempts: %lu\n",
    (unsigned long)stats.attempts
  );

  Serial.printf(
    "Measured rate: %.3f Hz\n",
    measuredHz
  );

  Serial.printf(
    "Timestamp-derived rate: %.3f Hz\n",
    timestampHz
  );

  Serial.printf(
    "Failed sets: %lu\n",
    (unsigned long)stats.failedSets
  );

  Serial.printf(
    "I2C errors: %lu\n",
    (unsigned long)stats.i2cErrors
  );

  Serial.printf(
    "Missed schedule slots: %lu\n",
    (unsigned long)stats.missedSlots
  );

  Serial.printf(
    "Max read time: %lu us\n",
    (unsigned long)stats.maxReadUs
  );

  if (finishedMode == 3) {
    Serial.printf(
      "Wi-Fi telemetry requests: %lu\n",
      (unsigned long)stats.telemetryRequests
    );

    Serial.printf(
      "Maximum Wi-Fi clients: %lu\n",
      (unsigned long)stats.maxWiFiClients
    );
  }

  Serial.printf(
    "RATE: %s\n",
    rateOK ? "PASS" : "FAIL"
  );

  Serial.printf(
    "READ INTEGRITY: %s\n",
    dataOK ? "PASS" : "FAIL"
  );

  if (finishedMode == 3) {
    Serial.printf(
      "TELEMETRY ACTIVITY: %s\n",
      wifiOK ? "PASS" : "FAIL"
    );
  }

  Serial.printf(
    "\nOVERALL: %s\n",
    pass ? "PASS" : "FAIL"
  );

  Serial.println("================================");
}

// ========================================
// PRINT COMMANDS
// ========================================

void printMenu() {
  Serial.println();
  Serial.println("======== PM-IT-03 MENU ========");
  Serial.println("1 = TEST 10 Hz / 60 s");
  Serial.println("2 = TEST 20 Hz / 60 s");
  Serial.println("w = START WI-FI ACCESS POINT");
  Serial.println("3 = TEST 20 Hz + Wi-Fi / 5 min");
  Serial.println("g = RECALIBRATE GYRO");
  Serial.println("p = PRINT LATEST CAL DATA");
  Serial.println("h = SHOW MENU");
  Serial.println("================================");
}

// ========================================
// PRINT CALIBRATED SENSOR DATA
// ========================================

void printLatest() {
  if (!latestValid) {
    Serial.println("NO SAMPLE YET");
    return;
  }

  for (int i = 0; i < NUM_MPU; i++) {
    Serial.printf(
      "\nMPU%d - %s\n",
      i + 1, sensorName[i]
    );

    Serial.printf(
      "CAL ACC: Ax=%+.3f Ay=%+.3f Az=%+.3f\n",
      latest[i].a[0],
      latest[i].a[1],
      latest[i].a[2]
    );

    Serial.printf(
      "MAG=%.3f m/s2 | ERROR=%+.2f%%\n",
      latest[i].magnitude,
      (latest[i].magnitude / G0 - 1.0f) * 100
    );

    Serial.printf(
      "GYRO: Gx=%+.3f Gy=%+.3f Gz=%+.3f\n",
      latest[i].g[0],
      latest[i].g[1],
      latest[i].g[2]
    );

    Serial.printf(
      "Roll=%+.2f Pitch=%+.2f\n",
      latest[i].roll,
      latest[i].pitch
    );
  }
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
  Serial.println("PBL6 - PM-IT-03");
  Serial.println("KEEP PREVIOUS ACCEL CALIBRATION");

  int success = 0;

  for (int i = 0; i < NUM_MPU; i++) {
    for (int attempt = 0; attempt < 3; attempt++) {
      if (initMPU(i)) {
        mpuReady[i] = true;
        success++;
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
    success
  );

  Serial.println(
    "KEEP SENSOR PLATE STILL FOR GYRO CAL"
  );

  delay(5000);

  calibrateGyro();

  printMenu();
}

// ========================================
// MAIN LOOP
// ========================================

void loop() {
  if (wifiStarted) {
    server.handleClient();
  }

  // Handle serial commands
  while (Serial.available()) {
    char cmd = (char)Serial.read();

    if (cmd == '\n' || cmd == '\r')
      continue;

    if (testMode != 0) {
      Serial.println(
        "TEST RUNNING - WAIT FOR REPORT"
      );
      continue;
    }

    if (cmd == '1') {
      startTest(1);
    }
    else if (cmd == '2') {
      startTest(2);
    }
    else if (cmd == '3') {
      startTest(3);
    }
    else if (cmd == 'w') {
      startWiFi();
    }
    else if (cmd == 'g') {
      calibrateGyro();
    }
    else if (cmd == 'p') {
      printLatest();
    }
    else if (cmd == 'h') {
      printMenu();
    }
  }

  if (testMode == 0) {
    delay(2);
    return;
  }

  // Track Wi-Fi clients during test 3
  if (testMode == 3 && wifiStarted) {
    uint32_t clients =
      WiFi.softAPgetStationNum();

    if (clients > stats.maxWiFiClients)
      stats.maxWiFiClients = clients;
  }

  if (millis() - testStartMs >= testDurationMs) {
    finishTest();
    return;
  }

  // Precise scheduler based on micros()
  uint32_t now = micros();

  if ((int32_t)(now - nextSampleUs) >= 0) {
    uint32_t lateUs = now - nextSampleUs;

    if (lateUs >= periodUs) {
      uint32_t missed = lateUs / periodUs;

      stats.missedSlots += missed;

      nextSampleUs +=
        (missed + 1) * periodUs;
    }
    else {
      nextSampleUs += periodUs;
    }

    sampleAllSensors();
  }
}
