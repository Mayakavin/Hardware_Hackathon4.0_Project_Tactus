// Standalone Servo Raster Scan Test (90 deg Offset & Axis Fixed)
#include <ESP32Servo.h>
#include <math.h>

const int SERVO1_PIN = 9;
const int SERVO2_PIN = 10;
Servo servo1, servo2;

const float L1 = 12.5f;
const float L2 = 12.5f;
const float START_DIST_Y = 10.0f;
const float SHEET_LENGTH = 8.0f;
const float SHEET_WIDTH  = 10.0f;
const float STEP_CM      = 0.5f;
const float ROW_SPACING  = 1.5f;

const int   S1_DIR      = +1;
const int   S2_DIR      = -1;
const float S1_TRIM_DEG = 0.0f;
const float S2_TRIM_DEG = 0.0f;

const int SERVO_MIN = 0;
const int SERVO_MAX = 180;
const int STEP_DELAY_MS = 25;
const float MAX_REACH = 24.25f;
const float MIN_REACH = 3.0f;
const float MAX_JOINT_JUMP_DEG = 8.0f;

float curS1 = 0.0f;
float curS2 = 0.0f;

void sheetToArm(float u, float v, float &x, float &y) {
  x = u - (SHEET_WIDTH * 0.5f);
  y = START_DIST_Y + v;
}

bool ikSolve(float x, float y, float &servo1Angle, float &servo2Angle) {
  float r2 = x * x + y * y;
  float r = sqrt(r2);
  if (r > MAX_REACH || r < MIN_REACH) return false;
  float cosT2 = (r2 - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
  if (cosT2 < -1.0f || cosT2 > 1.0f) return false;
  float t2 = -acos(cosT2);
  float phi = atan2(y, x);
  float beta = atan2(L2 * sin(t2), L1 + L2 * cos(t2));
  float t1 = phi - beta;
  servo1Angle = S1_DIR * (t1 * 180.0f / PI) + S1_TRIM_DEG;
  servo2Angle = S2_DIR * (t2 * 180.0f / PI) + S2_TRIM_DEG;
  return !(servo1Angle < SERVO_MIN || servo1Angle > SERVO_MAX ||
           servo2Angle < SERVO_MIN || servo2Angle > SERVO_MAX);
}

void moveJoints(float target1, float target2) {
  float diff1 = target1 - curS1;
  float diff2 = target2 - curS2;
  int steps = max(1, (int)ceil(max(fabs(diff1), fabs(diff2)) / 2.0f));
  float start1 = curS1, start2 = curS2;
  for (int i = 1; i <= steps; i++) {
    float t = (float)i / steps;
    float eased = (1.0f - cos(t * PI)) / 2.0f;
    servo1.write((int)round(start1 + diff1 * eased));
    servo2.write((int)round(start2 + diff2 * eased));
    delay(STEP_DELAY_MS);
  }
  curS1 = target1;
  curS2 = target2;
}

bool moveLine(float u1, float v1, float u2, float v2) {
  float dist = sqrt((u2 - u1) * (u2 - u1) + (v2 - v1) * (v2 - v1));
  int steps = max(1, (int)ceil(dist / STEP_CM));
  for (int i = 1; i <= steps; i++) {
    float t = (float)i / steps;
    float x, y, a1, a2;
    sheetToArm(u1 + (u2 - u1) * t, v1 + (v2 - v1) * t, x, y);
    if (!ikSolve(x, y, a1, a2)) return false;
    if (fabs(a1 - curS1) > MAX_JOINT_JUMP_DEG || fabs(a2 - curS2) > MAX_JOINT_JUMP_DEG) {
      moveJoints(a1, a2);
    } else {
      servo1.write((int)round(a1));
      servo2.write((int)round(a2));
      curS1 = a1;
      curS2 = a2;
      delay(STEP_DELAY_MS);
    }
  }
  return true;
}

void runZigZagScan() {
  int numRows = max(1, (int)floor(SHEET_LENGTH / ROW_SPACING) + 1);
  for (int row = 0; row < numRows; row++) {
    float v = min(SHEET_LENGTH, row * ROW_SPACING);
    float uStart = (row % 2 == 0) ? 0.0f : SHEET_WIDTH;
    float uEnd   = (row % 2 == 0) ? SHEET_WIDTH : 0.0f;
    moveLine(uStart, v, uEnd, v);
    delay(150);
  }
  moveJoints(0.0f, 0.0f);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  servo1.setPeriodHertz(50);
  servo2.setPeriodHertz(50);
  servo1.attach(SERVO1_PIN, 500, 2400);
  delay(300);
  servo2.attach(SERVO2_PIN, 500, 2400);
  delay(300);
  servo1.write(0);
  servo2.write(0);
  delay(1500);
  runZigZagScan();
}

void loop() {}
