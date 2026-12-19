// Standalone QMC6309 Magnetometer Test (SDA=4, SCL=5, 100 kHz)
#include <Wire.h>
#include "PCBCUPID_QMC6309.h"
#include "ExponentialFilter.h"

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

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);

  if (!mag.begin()) {
    magInitialized = false;
    Serial.println("Sensor Status: Not Initialised (QMC6309 init failed)");
  } else {
    magInitialized = true;
    Serial.println("Sensor Status: OK (QMC6309 initialized)");
  }
}

void loop() {
  if (!magInitialized) {
    Serial.println("Sensor Status: Not Initialised");
    delay(1000);
    return;
  }

  int16_t rx, ry, rz;
  if (!mag.readRaw(rx, ry, rz)) {
    Serial.println("Sensor Read Error: Failed to read QMC6309");
    delay(200);
    return;
  }

  float xCal = rx - X_OFFSET;
  float yCal = ry - Y_OFFSET;
  float zCal = (float)rz;

  float heading = atan2(-xCal, yCal) + DECLINATION;
  if (heading < 0) heading += 2.0f * PI;
  if (heading > 2.0f * PI) heading -= 2.0f * PI;
  headingFilter.update(heading * 180.0f / PI);
  float smoothedHeading = headingFilter.get();

  float magTotal = sqrt(xCal * xCal + yCal * yCal + zCal * zCal);
  if (!baselineSet) {
    baselineMag = magTotal;
    baselineSet = true;
  }
  float magDelta = fabs(magTotal - baselineMag);
  bool dentDetected = (magDelta >= DENT_THRESHOLD);

  Serial.printf("Heading: %.1f deg (%s) | magDelta: %.1f | Dent: %s\n",
                smoothedHeading,
                mag.headingToDirection(smoothedHeading),
                magDelta,
                dentDetected ? "YES" : "NO");
  delay(200);
}
