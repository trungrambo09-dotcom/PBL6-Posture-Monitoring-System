
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define BUTTON_PIN 27
#define TCA_ADDR 0x70
#define MPU_ADDR 0x68
#define N 6

const char* WIFI_NAME = "PBL6_IMU_TEST";
const char* WIFI_PASS = "pbl6test";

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

bool zeroReady = false;
bool sensorsHealthy = false;
bool filterReady = false;
bool nvsReady = false;

float rawBend = 0;
float filteredBend = 0;

enum Risk { ACCEPTABLE, WARNING, CRITICAL };
Risk risk = ACCEPTABLE;

bool alertOn = false;
uint32_t warningStart = 0;
uint32_t sampleCount = 0;
uint32_t readErrors = 0;
uint32_t lastSampleUs = 0;
uint32_t lastPrintMs = 0;
uint32_t lastDataMs = 0;

bool lastRawButton = HIGH;
bool stableButton = HIGH;
uint32_t buttonChangedAt = 0;

const float EMA_ALPHA = 0.30f;
const float WARN_ON = 20.0f;
const float WARN_OFF = 18.0f;
const float CRIT_ON = 60.0f;
const float CRIT_OFF = 58.0f;
const uint32_t HOLD_MS = 4000;

// =====================================
// I2C / TCA9548A
// =====================================

bool selectTCA(uint8_t ch) {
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

  if (Wire.requestFrom((uint8_t)MPU_ADDR,
                       (uint8_t)1) != 1)
    return false;

  val = Wire.read();
  return true;
}

bool initMPU(uint8_t ch) {
  if (!selectTCA(ch)) return false;

  uint8_t id = 0;
  if (!readReg(0x75, id)) return false;

  Serial.printf("MPU%d ID=0x%02X\n",
                ch + 1, id);

  if (id != 0x68 && id != 0x70 &&
      id != 0x74)
    Serial.println("WARNING: UNKNOWN ID");

  if (!writeReg(0x6B, 0x00)) return false;
  delay(100);
  if (!writeReg(0x1A, 0x04)) return false;
  if (!writeReg(0x1B, 0x00)) return false;
  if (!writeReg(0x1C, 0x00)) return false;

  return true;
}

bool readMPU(uint8_t ch, SensorData &d) {
  if (!selectTCA(ch)) return false;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom((uint8_t)MPU_ADDR,
                       (uint8_t)14) != 14)
    return false;

  uint8_t b[14];
  for (int i = 0; i < 14; i++)
    b[i] = Wire.read();

  for (int j = 0; j < 3; j++) {
    int p = 2 * j;
    int16_t a = (int16_t)(
      ((uint16_t)b[p] << 8) | b[p+1]);

    p = 8 + 2 * j;
    int16_t g = (int16_t)(
      ((uint16_t)b[p] << 8) | b[p+1]);

    d.a[j] = a * (9.80665f / 16384.0f);
    d.g[j] = g / 131.0f;
  }
  return true;
}

float pitch(uint8_t ch, const SensorData &d) {
  float ax = (d.a[0] - accBias[ch][0])
             * accScale[ch][0];
  float az = (d.a[2] - accBias[ch][2])
             * accScale[ch][2];

  return atan2f(-ax, az) * 57.2957795f;
}

float angleDiff(float a, float b) {
  float x = a - b;
  while (x > 180) x -= 360;
  while (x < -180) x += 360;
  return x;
}

// =====================================
// GYROSCOPE OFFSET
// =====================================

void calibrateGyro() {
  double sum[N][3] = {};
  double sq[N][3] = {};
  int count[N] = {};
  int pass = 0;

  Serial.println("GYRO CAL: KEEP STILL");

  for (int k = 0; k < 300; k++) {
    for (int i = 0; i < N; i++) {
      if (!sensorOK[i]) continue;

      SensorData d;
      if (!readMPU(i, d)) continue;

      count[i]++;
      for (int j = 0; j < 3; j++) {
        sum[i][j] += d.g[j];
        sq[i][j] += (double)d.g[j] * d.g[j];
      }
    }
    delay(10);
  }

  for (int i = 0; i < N; i++) {
    bool ok = count[i] >= 285;

    if (count[i]) {
      for (int j = 0; j < 3; j++) {
        double mean = sum[i][j] / count[i];
        double v = sq[i][j] / count[i]
                   - mean * mean;
        if (v < 0) v = 0;
        gyroOffset[i][j] = mean;
        if (sqrt(v) > 0.80) ok = false;
      }
    }

    if (ok) pass++;
    Serial.printf("MPU%d GYRO %s\n",
                  i+1, ok ? "OK" : "UNSTABLE");
  }

  Serial.printf("GYRO CAL: %d/6\n", pass);
}

// =====================================
// POSTURE ZERO + NVS
// =====================================

void resetRisk() {
  risk = ACCEPTABLE;
  alertOn = false;
  warningStart = 0;
  filterReady = false;
}

void loadZero() {
  if (!nvsReady) return;
  if (!prefs.getBool("valid", false)) return;
  if (prefs.getBytesLength("zero")
      != sizeof(zeroAngle)) return;

  float saved[N];
  if (prefs.getBytes("zero", saved,
                     sizeof(saved)) != sizeof(saved))
    return;

  for (int i = 0; i < N; i++) {
    if (!isfinite(saved[i]) ||
        fabsf(saved[i]) > 180)
      return;
  }

  memcpy(zeroAngle, saved, sizeof(saved));
  zeroReady = true;
  Serial.println("SAVED ZERO RESTORED");
}

void calibrateZero() {
  uint32_t beginMs = millis();
  double sum[N] = {};
  double sq[N] = {};
  float newZero[N] = {};

  Serial.println("BUTTON: ZERO CAL START");

  for (int k = 0; k < 50; k++) {
    for (int i = 0; i < N; i++) {
      SensorData d;

      if (!sensorOK[i] || !readMPU(i, d)) {
        Serial.printf("MPU%d READ FAILED\n", i+1);
        return;
      }

      float p = pitch(i, d);
      sum[i] += p;
      sq[i] += (double)p * p;
    }
    delay(10);
  }

  for (int i = 0; i < N; i++) {
    double m = sum[i] / 50.0;
    double v = sq[i] / 50.0 - m * m;
    if (v < 0) v = 0;

    if (sqrt(v) > 1.0) {
      Serial.printf("MPU%d MOVING: CAL FAILED\n",
                    i+1);
      return;
    }
    newZero[i] = (float)m;
  }

  memcpy(zeroAngle, newZero, sizeof(newZero));
  zeroReady = true;
  resetRisk();

  bool saved = false;
  if (nvsReady) {
    prefs.putBool("valid", false);
    saved = prefs.putBytes(
      "zero", zeroAngle, sizeof(zeroAngle))
      == sizeof(zeroAngle);

    if (saved)
      saved = prefs.putBool("valid", true);
  }

  Serial.printf("ZERO CAL TIME: %lu ms\n",
    (unsigned long)(millis() - beginMs));
  Serial.printf("NVS SAVE: %s\n",
                saved ? "OK" : "FAILED");
}

void checkButton() {
  bool raw = digitalRead(BUTTON_PIN);

  if (raw != lastRawButton) {
    lastRawButton = raw;
    buttonChangedAt = millis();
  }

  if ((uint32_t)(millis() - buttonChangedAt)
      >= 30 && raw != stableButton) {
    stableButton = raw;

    if (stableButton == LOW)
      calibrateZero();
  }
}

// =====================================
// PM-IT-07 RISK LOGIC
// =====================================

const char* riskText(Risk s) {
  if (s == ACCEPTABLE) return "ACCEPTABLE";
  if (s == WARNING) return "WARNING";
  return "CRITICAL";
}

void evaluateRisk(float a, uint32_t now) {
  Risk next = risk;

  if (risk == CRITICAL) {
    if (a <= CRIT_OFF)
      next = (a <= WARN_OFF)
             ? ACCEPTABLE : WARNING;
  }
  else {
    if (a > CRIT_ON)
      next = CRITICAL;
    else if (risk == ACCEPTABLE && a > WARN_ON)
      next = WARNING;
    else if (risk == WARNING && a <= WARN_OFF)
      next = ACCEPTABLE;
  }

  if (next != risk) {
    risk = next;
    warningStart = (risk == WARNING) ? now : 0;

    Serial.printf("EVENT,%lu,STATE,%s,%.2f\n",
      (unsigned long)now, riskText(risk), a);
  }

  bool newAlert = false;

  if (risk == CRITICAL) {
    newAlert = true;
  }
  else if (risk == WARNING) {
    newAlert =
      (uint32_t)(now - warningStart) >= 4000UL;
  }

  if (newAlert != alertOn) {
    alertOn = newAlert;
    Serial.printf("EVENT,%lu,ALERT,%s,%.2f\n",
      (unsigned long)now,
      alertOn ? "ON" : "OFF", a);
  }
}

void sampleAll() {
  float p[N];

  for (int i = 0; i < N; i++) {
    SensorData d;

    if (!sensorOK[i] || !readMPU(i, d)) {
      readErrors++;
      sensorsHealthy = false;
      resetRisk();
      return;
    }

    p[i] = pitch(i, d);
  }

  sensorsHealthy = true;
  sampleCount++;
  lastDataMs = millis();

  if (!zeroReady) return;

  for (int i = 0; i < N; i++)
    angles[i] = angleDiff(p[i], zeroAngle[i]);

  // Bench test: MPU1 represents trunk angle
  rawBend = angles[0];

  if (!filterReady) {
    filteredBend = rawBend;
    filterReady = true;
  }
  else {
    filteredBend =
      0.30f * rawBend + 0.70f * filteredBend;
  }

  evaluateRisk(filteredBend, millis());
}

// =====================================
// WEB PAGE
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
* {box-sizing:border-box}
body {
  margin:0;
  font-family:Arial,sans-serif;
  background:#101827;
  color:#edf2fb;
}
main {max-width:950px;margin:auto;padding:18px}
h1 {font-size:25px;margin:6px 0}
small,.muted {color:#a7b5c9}
.top {
  display:flex;justify-content:space-between;
  align-items:center;gap:12px;flex-wrap:wrap
}
.panel {
  background:#1b293c;
  border:1px solid #304359;
  padding:18px;
  border-radius:14px;margin-top:15px
}
.status {
  text-align:center;
  border-radius:12px;
  padding:23px 12px;
  background:#176447
}
.status.warning {background:#956518}
.status.critical {background:#a93239}
.status.error {background:#555b68}
.status h2 {
  font-size:32px;margin:4px 0
}
.grid {
  display:grid;
  grid-template-columns:repeat(3,1fr);
  gap:12px;margin-top:15px
}
.sensor {
  background:#1b293c;
  border:1px solid #304359;
  border-radius:12px;
  padding:16px
}
.sensor strong {
  font-size:27px;display:block;margin-top:9px
}
.metrics {
  display:grid;grid-template-columns:
  repeat(3,1fr);gap:12px
}
.metric {
  background:#24344a;
  border-radius:10px;padding:12px
}
.metric b {display:block;margin-top:7px}
table {width:100%;border-collapse:collapse}
td,th {
  text-align:left;padding:9px;
  border-bottom:1px solid #34465a;
  font-size:13px
}
#connection {font-weight:bold}
button {
  background:#354963;color:white;
  border:0;border-radius:7px;
  padding:8px 12px;cursor:pointer
}
@media(max-width:600px) {
  .grid {grid-template-columns:repeat(2,1fr)}
  .metrics {grid-template-columns:repeat(2,1fr)}
  h1 {font-size:21px}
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

  <section id="status" class="status error">
    <h2 id="state">CONNECTING</h2>
    <div id="description">Waiting for ESP32</div>
  </section>

  <div class="grid" id="sensors"></div>

  <section class="panel">
    <h3>System Information</h3>
    <div class="metrics">
      <div class="metric">Trunk angle
        <b id="bend">--</b></div>
      <div class="metric">Warning hold
        <b id="hold">--</b></div>
      <div class="metric">Software alert
        <b id="alert">--</b></div>
      <div class="metric">Sampling count
        <b id="samples">--</b></div>
      <div class="metric">Read errors
        <b id="errors">--</b></div>
      <div class="metric">Battery
        <b>Not available</b></div>
      <div class="metric">Wi-Fi clients
        <b id="clients">--</b></div>
      <div class="metric">Posture zero
        <b id="zero">--</b></div>
      <div class="metric">Uptime
        <b id="uptime">--</b></div>
    </div>
  </section>

  <section class="panel">
    <div class="top">
      <h3>State History (This Browser Session)</h3>
      <button onclick="clearHistory()">Clear</button>
    </div>
    <table>
      <thead>
        <tr><th>ESP32 time</th>
        <th>State</th><th>Angle</th>
        <th>Alert</th></tr>
      </thead>
      <tbody id="history"></tbody>
    </table>
    <p class="muted">History is temporary and
    resets when the page reloads.</p>
  </section>
</main>

<script>
const labels = [
 "Upper back","Left upper arm",
 "Left forearm","Right upper arm",
 "Right forearm","Hip"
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
      `<tr><td>${x.t}</td>
       <td>${x.state}</td>
       <td>${x.angle}</td>
       <td>${x.alert}</td></tr>`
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
    if (!d.healthy) state = "SENSOR ERROR";
    else if (!d.zeroReady) state = "NOT CALIBRATED";

    $("status").className =
      "status " +
      (state === "WARNING" ? "warning" :
       state === "CRITICAL" ? "critical" :
       state === "ACCEPTABLE" ? "" : "error");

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
      d.bend === null ? "--" :
      d.bend.toFixed(2)+"°";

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

    const key = state+"|"+d.alert;

    if (key !== lastKey) {
      history.push({
        t:(d.uptimeMs/1000).toFixed(1)+" s",
        state:state,
        angle:d.bend === null
          ? "--" : d.bend.toFixed(2)+"°",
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
  json.reserve(650);

  bool healthy = sensorsHealthy &&
    (uint32_t)(millis()-lastDataMs) < 500;

  json += "{";
  json += "\"healthy\":";
  json += healthy ? "true" : "false";

  json += ",\"zeroReady\":";
  json += zeroReady ? "true" : "false";

  json += ",\"state\":\"";
  json += riskText(risk);
  json += "\"";

  json += ",\"alert\":";
  json += (healthy && zeroReady && alertOn)
       ? "true" : "false";

  json += ",\"angles\":[";
  for (int i = 0; i < N; i++) {
    if (i) json += ",";
    if (healthy && zeroReady)
      json += String(angles[i], 2);
    else
      json += "null";
  }
  json += "]";

  json += ",\"bend\":";
  json += (healthy && zeroReady)
        ? String(filteredBend, 2)
        : "null";

  uint32_t hold = 0;
  if (healthy && zeroReady && risk == WARNING)
    hold = millis() - warningStart;

  json += ",\"holdMs\":" + String(hold);
  json += ",\"samples\":" + String(sampleCount);
  json += ",\"errors\":" + String(readErrors);
  json += ",\"clients\":" +
          String(WiFi.softAPgetStationNum());
  json += ",\"uptimeMs\":" + String(millis());
  json += "}";

  web.sendHeader("Cache-Control", "no-store");
  web.send(200, "application/json", json);
}

// =====================================
// SETUP
// =====================================

void setup() {
  Serial.begin(115200);
  delay(1500);

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  stableButton = digitalRead(BUTTON_PIN);
  lastRawButton = stableButton;

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(100);

  Serial.println();
  Serial.println("PBL6 - PM-IT-10 DASHBOARD");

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

  Serial.printf("INITIALIZED: %d/6\n", success);

  nvsReady = prefs.begin("pbl6posture", false);
  loadZero();

  delay(5000);
  calibrateGyro();

  WiFi.mode(WIFI_AP);
  bool apOK = WiFi.softAP(
    WIFI_NAME, WIFI_PASS);

  Serial.printf("AP START: %s\n",
                apOK ? "OK" : "FAIL");
  Serial.print("IP: ");
  Serial.println(WiFi.softAPIP());

  web.on("/", HTTP_GET, []() {
    web.send_P(200, "text/html", HTML);
  });

  web.on("/data", HTTP_GET, handleData);
  web.onNotFound([]() {
    web.send(404, "text/plain", "Not found");
  });

  web.begin();

  lastSampleUs = micros();
  lastPrintMs = millis();

  Serial.println("SYSTEM READY");
  Serial.println("BUTTON GPIO27 = POSTURE ZERO");
  Serial.println("SERIAL: z=ZERO, p=STATUS");
}

// =====================================
// MAIN LOOP
// =====================================

void loop() {
  web.handleClient();
  checkButton();

  while (Serial.available()) {
    char cmd = Serial.read();

    if (cmd == 'z')
      calibrateZero();

    if (cmd == 'p') {
      Serial.printf(
        "Angle=%.2f State=%s Alert=%s "
        "Samples=%lu Errors=%lu\n",
        filteredBend,
        riskText(risk),
        alertOn ? "ON" : "OFF",
        (unsigned long)sampleCount,
        (unsigned long)readErrors);
    }
  }

  uint32_t now = micros();

  if ((uint32_t)(now-lastSampleUs)
      >= 50000UL) {
    lastSampleUs += 50000UL;

    if ((uint32_t)(micros()-lastSampleUs)
        >= 50000UL)
      lastSampleUs = micros();

    sampleAll();
  }

  if ((uint32_t)(millis()-lastPrintMs)
      >= 5000UL) {
    lastPrintMs = millis();

    Serial.printf(
      "WEB CLIENTS=%d RATE SAMPLES=%lu "
      "STATE=%s\n",
      WiFi.softAPgetStationNum(),
      (unsigned long)sampleCount,
      riskText(risk));
  }

  delay(1);
}
