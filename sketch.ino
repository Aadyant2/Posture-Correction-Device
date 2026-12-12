#include <Wire.h>
#include <Adafruit_MPU6050.h>

// ---------- Pins (XIAO ESP32-C6) ----------
const int SDA_PIN = 22;   // D4
const int SCL_PIN = 23;   // D5
const int LED_PIN = 2;    // D2

// ---------- Tuning ----------
const float THRESHOLD_DEG   = 15.0;   // change in angle difference that counts as bad
const float HYSTERESIS_DEG  = 5.0;    // must fall below (THRESHOLD - this) to clear
const unsigned long BAD_HOLD_MS = 2000; // bad posture must last this long before LED turns on
const float ALPHA = 0.98;             // complementary filter: gyro weight
const int CAL_SAMPLES = 100;          // calibration samples (~2 s)

// ---------- Sensors ----------
Adafruit_MPU6050 mpuUpper;  // address 0x68 (AD0 -> GND)
Adafruit_MPU6050 mpuLower;  // address 0x69 (AD0 -> 3V3)

// ---------- State ----------
float angleUpper = 0, angleLower = 0;
float baselineDiff = 0;
bool alertOn = false;
unsigned long lastMicros = 0;
unsigned long badSince = 0;

// Tilt from gravity direction, in degrees.
// Assumes Y points up when upright and a forward slouch rotates about X.
// If your readings don't respond, try atan2(a.acceleration.x, a.acceleration.y)
float accelAngle(sensors_event_t &a) {
  return atan2(a.acceleration.z, a.acceleration.y) * 180.0 / PI;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);

  if (!mpuUpper.begin(0x68)) {
    Serial.println("Upper MPU6050 (0x68) not found. Check wiring.");
    while (1) delay(10);
  }
  if (!mpuLower.begin(0x69)) {
    Serial.println("Lower MPU6050 (0x69) not found. Check AD0 on sensor 2.");
    while (1) delay(10);
  }

  // Calibration: hold upright posture
  Serial.println("Sit upright - calibrating...");
  float sumU = 0, sumL = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    sensors_event_t a, g, t;
    mpuUpper.getEvent(&a, &g, &t);
    sumU += accelAngle(a);
    mpuLower.getEvent(&a, &g, &t);
    sumL += accelAngle(a);
    delay(20);
  }
  angleUpper = sumU / CAL_SAMPLES;
  angleLower = sumL / CAL_SAMPLES;
  baselineDiff = angleUpper - angleLower;

  lastMicros = micros();
  Serial.printf("Calibration done. Baseline diff = %.1f deg\n", baselineDiff);
}

void loop() {
  sensors_event_t aU, gU, tU, aL, gL, tL;
  mpuUpper.getEvent(&aU, &gU, &tU);
  mpuLower.getEvent(&aL, &gL, &tL);

  // Time step
  unsigned long now = micros();
  float dt = (now - lastMicros) / 1e6;
  lastMicros = now;

  // Complementary filter for each sensor (gyro rad/s -> deg/s)
  angleUpper = ALPHA * (angleUpper + (gU.gyro.x * 180.0 / PI) * dt)
             + (1.0 - ALPHA) * accelAngle(aU);
  angleLower = ALPHA * (angleLower + (gL.gyro.x * 180.0 / PI) * dt)
             + (1.0 - ALPHA) * accelAngle(aL);

  // Angle difference relative to upright baseline
  float diff = angleUpper - angleLower;
  float deviation = fabs(diff - baselineDiff);

  // Threshold with hysteresis
  bool bad = alertOn ? (deviation > THRESHOLD_DEG - HYSTERESIS_DEG)
                     : (deviation > THRESHOLD_DEG);

  // Must stay bad for BAD_HOLD_MS before alert
  if (bad) {
    if (badSince == 0) badSince = millis();
    if (millis() - badSince > BAD_HOLD_MS) alertOn = true;
  } else {
    badSince = 0;
    alertOn = false;
  }

  digitalWrite(LED_PIN, alertOn ? HIGH : LOW);

  Serial.printf("Upper=%.1f  Lower=%.1f  Diff=%.1f  Dev=%.1f  %s\n",
                angleUpper, angleLower, diff, deviation,
                alertOn ? "BAD" : "GOOD");

  delay(20);
}