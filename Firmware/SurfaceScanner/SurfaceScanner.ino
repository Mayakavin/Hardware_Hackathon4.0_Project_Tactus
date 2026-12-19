// ============================================================================
// FluxTouch / SurfaceScanner: Integrated Surface & Alignment Inspection System
// Board: Glyph ESP32-S3 (ESP32S3 Dev Module, 4MB Flash, USB CDC On Boot)
// Wi-Fi AP: "SurfaceScanner" -> http://192.168.4.1 (CORS enabled)
// ============================================================================

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include <math.h>
#include "PCBCUPID_QMC6309.h"
#include "ExponentialFilter.h"

// ── Wi-Fi AP & WebServer ─────────────────────────────────────────────────────
const char* AP_SSID = "SurfaceScanner";
const char* AP_PASS = ""; // Open AP; set >=8 chars if password desired
WebServer server(80);

// ── Limit Switches (GPIO 13, 14, 15, 16) ─────────────────────────────────────
const int SW1_PIN = 13;
const int SW2_PIN = 14;
const int SW3_PIN = 15;
const int SW4_PIN = 16;

// ── QMC6309 Magnetometer (SDA=4, SCL=5, 100 kHz) ─────────────────────────────
const int I2C_SDA = 4;
const int I2C_SCL = 5;
PCBCUPID_QMC6309 mag(Wire);
ExponentialFilter headingFilter(0.2, 0.0);

const float X_OFFSET = 3485.0f;
const float Y_OFFSET = 1290.0f;
const float DECLINATION = 0.22f;
const float DENT_THRESHOLD = 250.0f;

bool magInitialized = false;
bool baselineSet = false;
float baselineMag = 0.0f;

// ── Servos & Kinematics (D9 Shoulder, D10 Elbow) ─────────────────────────────
const int SERVO1_PIN = 9;
const int SERVO2_PIN = 10;
Servo servo1, servo2;

const float L1 = 12.5f;
const float L2 = 12.5f;
const float MAX_REACH = 24.5f;
const float MIN_REACH = 3.0f;

// 90-deg offset & axis fix: width -> X, depth -> +Y (forward from base)
const int   S1_DIR      = +1;
const int   S2_DIR      = -1;
const float S1_TRIM_DEG = 0.0f;  // Adjust by ±90.0f if servo 0 deg = +Y forward
const float S2_TRIM_DEG = 0.0f;

// ── Scan Parameters & State Machine ──────────────────────────────────────────
float targetWidth     = 10.0f;
float targetLength    = 8.0f;
float targetStartDist = 10.0f;

const int RADIAL_ROWS = 6;
const int SWEEP_COLS  = 6;
const int TOTAL_POINTS = RADIAL_ROWS * SWEEP_COLS;
const unsigned long STEP_INTERVAL_MS = 180;

String scanMode = "IDLE"; // IDLE, SCANNING, COMPLETE, STOPPED, HOMED
int scanStepIdx = 0;
unsigned long lastStepMs = 0;

// Telemetry state
float curX = 0.0f, curY = 0.0f;
float curR = 0.0f, curAngle = 90.0f;
float curS1 = 0.0f, curS2 = 0.0f;
int   curRow = 0, curCol = 0;
float curHeading = 0.0f;
float curMagDelta = 0.0f;
bool  curDent = false;
int   curProgress = 0;

// ── Helpers ──────────────────────────────────────────────────────────────────
void sendCORS() {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}

void readSwitches(bool &s1, bool &s2, bool &s3, bool &s4, bool &aligned) {
  s1 = (digitalRead(SW1_PIN) == LOW);
  s2 = (digitalRead(SW2_PIN) == LOW);
  s3 = (digitalRead(SW3_PIN) == LOW);
  s4 = (digitalRead(SW4_PIN) == LOW);
  aligned = (s1 && s2 && s3 && s4);
}

void updateMagnetometer() {
  if (!magInitialized) {
    curMagDelta = 0.0f;
    curDent = false;
    return;
  }

  int16_t rx, ry, rz;
  if (!mag.readRaw(rx, ry, rz)) {
    return;
  }

  float xCal = rx - X_OFFSET;
  float yCal = ry - Y_OFFSET;
  float zCal = (float)rz;

  float heading = atan2(-xCal, yCal) + DECLINATION;
  if (heading < 0) heading += 2.0f * PI;
  if (heading > 2.0f * PI) heading -= 2.0f * PI;
  headingFilter.update(heading * 180.0f / PI);
  curHeading = headingFilter.get();

  float magTotal = sqrt(xCal * xCal + yCal * yCal + zCal * zCal);
  if (!baselineSet) {
    baselineMag = magTotal;
    baselineSet = true;
  }
  curMagDelta = fabs(magTotal - baselineMag);
  curDent = (curMagDelta >= DENT_THRESHOLD);
}

bool ikSolve(float x, float y, float &s1Out, float &s2Out) {
  float r2 = x * x + y * y;
  float r = sqrt(r2);
  if (r > MAX_REACH || r < MIN_REACH) return false;

  float cosT2 = (r2 - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
  if (cosT2 < -1.0f || cosT2 > 1.0f) return false;

  float t2 = -acos(cosT2);
  float phi = atan2(y, x);
  float beta = atan2(L2 * sin(t2), L1 + L2 * cos(t2));
  float t1 = phi - beta;

  s1Out = S1_DIR * (t1 * 180.0f / PI) + S1_TRIM_DEG;
  s2Out = S2_DIR * (t2 * 180.0f / PI) + S2_TRIM_DEG;

  if (s1Out < 0.0f || s1Out > 180.0f || s2Out < 0.0f || s2Out > 180.0f) {
    return false;
  }
  return true;
}

void moveServosSmooth(float target1, float target2) {
  float d1 = target1 - curS1;
  float d2 = target2 - curS2;
  int steps = max(1, (int)ceil(max(fabs(d1), fabs(d2)) / 2.0f));
  float s1Start = curS1, s2Start = curS2;

  for (int i = 1; i <= steps; i++) {
    float t = (float)i / steps;
    float eased = (1.0f - cos(t * PI)) / 2.0f;
    servo1.write((int)round(s1Start + d1 * eased));
    servo2.write((int)round(s2Start + d2 * eased));
    delay(15);
  }
  curS1 = target1;
  curS2 = target2;
}

void stepScanPoint() {
  if (scanStepIdx >= TOTAL_POINTS) {
    scanMode = "COMPLETE";
    curProgress = 100;
    return;
  }

  curRow = scanStepIdx / SWEEP_COLS;
  int colInRow = scanStepIdx % SWEEP_COLS;
  curCol = (curRow % 2 == 0) ? colInRow : (SWEEP_COLS - 1 - colInRow);

  float fracR = (RADIAL_ROWS == 1) ? 0.0f : (float)curRow / (RADIAL_ROWS - 1);
  float r = min(MAX_REACH, targetStartDist + fracR * targetLength);
  float thetaMax = atan2(targetWidth * 0.5f, targetStartDist);
  float fracA = ((float)curCol / (SWEEP_COLS - 1)) * 2.0f - 1.0f;
  float mathAngle = (PI / 2.0f) - (fracA * thetaMax);

  float x = r * cos(mathAngle);
  float y = r * sin(mathAngle);

  float s1, s2;
  if (ikSolve(x, y, s1, s2)) {
    moveServosSmooth(s1, s2);
    curX = x;
    curY = y;
    curR = r;
    curAngle = mathAngle * 180.0f / PI;
  }

  updateMagnetometer();
  scanStepIdx++;
  curProgress = (int)round(((float)scanStepIdx / TOTAL_POINTS) * 100.0f);
}

// ── HTTP Handlers ────────────────────────────────────────────────────────────
void handleOptions() {
  sendCORS();
  server.send(204);
}

void handleData() {
  sendCORS();
  bool sw1, sw2, sw3, sw4, aligned;
  readSwitches(sw1, sw2, sw3, sw4, aligned);
  updateMagnetometer();

  String json = "{";
  json += "\"x\":" + String(curX, 2) + ",";
  json += "\"y\":" + String(curY, 2) + ",";
  json += "\"r\":" + String(curR, 2) + ",";
  json += "\"angle\":" + String(curAngle, 1) + ",";
  json += "\"row\":" + String(curRow) + ",";
  json += "\"col\":" + String(curCol) + ",";
  json += "\"t1\":" + String((int)round(curS1)) + ",";
  json += "\"t2\":" + String((int)round(curS2)) + ",";
  json += "\"heading\":" + String(curHeading, 1) + ",";
  json += "\"alignOffset\":" + String(aligned ? 0.0f : 5.0f, 1) + ",";
  json += "\"aligned\":" + String(aligned ? "true" : "false") + ",";
  json += "\"switches\":{\"sw1\":" + String(sw1 ? "true" : "false") +
          ",\"sw2\":" + String(sw2 ? "true" : "false") +
          ",\"sw3\":" + String(sw3 ? "true" : "false") +
          ",\"sw4\":" + String(sw4 ? "true" : "false") + "},";
  json += "\"magDelta\":" + String((int)round(curMagDelta)) + ",";
  json += "\"dent\":" + String(curDent ? "true" : "false") + ",";
  json += "\"sensorOk\":" + String(magInitialized ? "true" : "false") + ",";
  json += "\"sensorStatus\":\"" + String(magInitialized ? "OK" : "Not Initialised") + "\",";
  json += "\"progress\":" + String(curProgress) + ",";
  json += "\"mode\":\"" + scanMode + "\"";
  json += "}";

  server.send(200, "application/json", json);
}

void handleStart() {
  sendCORS();
  bool sw1, sw2, sw3, sw4, aligned;
  readSwitches(sw1, sw2, sw3, sw4, aligned);

  if (!aligned) {
    server.send(409, "application/json",
                "{\"ok\":false,\"error\":\"MISALIGNED: All 4 limit switches must be pressed\"}");
    return;
  }

  if (server.hasArg("w"))  targetWidth     = max(1.0f, server.arg("w").toFloat());
  if (server.hasArg("h"))  targetLength    = max(1.0f, server.arg("h").toFloat());
  if (server.hasArg("d0")) targetStartDist = max(2.0f, server.arg("d0").toFloat());

  baselineSet = false;
  scanStepIdx = 0;
  curProgress = 0;
  scanMode = "SCANNING";
  lastStepMs = 0;

  server.send(200, "application/json", "{\"ok\":true,\"mode\":\"SCANNING\"}");
}

void handleHome() {
  sendCORS();
  scanMode = "HOMED";
  curProgress = 0;
  moveServosSmooth(0.0f, 0.0f);
  curX = 25.0f;
  curY = 0.0f;
  curR = 25.0f;
  curAngle = 0.0f;
  server.send(200, "application/json", "{\"ok\":true,\"mode\":\"HOMED\"}");
}

void handleStop() {
  sendCORS();
  scanMode = "STOPPED";
  server.send(200, "application/json", "{\"ok\":true,\"mode\":\"STOPPED\"}");
}

// ── Setup & Main Loop ────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(SW1_PIN, INPUT_PULLUP);
  pinMode(SW2_PIN, INPUT_PULLUP);
  pinMode(SW3_PIN, INPUT_PULLUP);
  pinMode(SW4_PIN, INPUT_PULLUP);

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  magInitialized = mag.begin();
  Serial.println(magInitialized ? "QMC6309: OK" : "QMC6309: Not Initialised");

  servo1.setPeriodHertz(50);
  servo2.setPeriodHertz(50);
  servo1.attach(SERVO1_PIN, 500, 2400);
  delay(250);
  servo2.attach(SERVO2_PIN, 500, 2400);
  delay(250);
  servo1.write(0);
  servo2.write(0);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());

  server.on("/data",  HTTP_GET, handleData);
  server.on("/start", HTTP_GET, handleStart);
  server.on("/home",  HTTP_GET, handleHome);
  server.on("/stop",  HTTP_GET, handleStop);

  server.on("/data",  HTTP_OPTIONS, handleOptions);
  server.on("/start", HTTP_OPTIONS, handleOptions);
  server.on("/home",  HTTP_OPTIONS, handleOptions);
  server.on("/stop",  HTTP_OPTIONS, handleOptions);

  server.begin();
  Serial.println("HTTP Server started on port 80");
}

void loop() {
  server.handleClient();

  if (scanMode == "SCANNING") {
    bool sw1, sw2, sw3, sw4, aligned;
    readSwitches(sw1, sw2, sw3, sw4, aligned);
    if (!aligned) {
      scanMode = "STOPPED";
      return;
    }

    unsigned long now = millis();
    if (now - lastStepMs >= STEP_INTERVAL_MS) {
      lastStepMs = now;
      stepScanPoint();
    }
  }
}
