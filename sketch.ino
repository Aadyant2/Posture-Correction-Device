#include <Wire.h>

// ================== SETTINGS ==================
#define TWO_SENSORS 1   // 1 = angle difference between two sensors

                        // 0 = single sensor (change from calibrated upright)
// Pins (XIAO ESP32-S3)
const int SDA_PIN = 5;  // D4
const int SCL_PIN = 6;  // D5
const int LED_PIN = 2;  // D1
const int BTN_PIN = 4;  // D3, optional recalibrate button to GND

// I2C addresses
const uint8_t ADDR_UPPER = 0x68;  // AD0 -> GND (or unconnected)
const uint8_t ADDR_LOWER = 0x69;  // AD0 -> 3V3

// Posture logic
const float THRESHOLD_DEG  = 15.0;      // change that counts as bad posture
const float HYSTERESIS_DEG = 5.0;       // must drop below (THRESHOLD - this) to clear
const unsigned long BAD_HOLD_MS = 2000; // must stay bad this long before LED turns on
const float ALPHA = 0.98;               // complementary filter: gyro weight
const int CAL_SAMPLES = 100;            // calibration samples (~2 s)
const float GYRO_SIGN = 1.0;            // set to -1.0 if the angle moves the wrong way
                                        // when you rotate the sensor

// ================== STATE ==================
float angleUpper = 0, angleLower = 0;
float baseline = 0;     // baseline diff (two sensors) or baseline angle (one sensor)
bool alertOn = false;
unsigned long lastMicros = 0;
unsigned long badSince = 0;

// ================== HELPERS ==================
// Keep any angle in the range -180..+180 so rotation never "jumps" to 360
float wrap180(float a) {
  while (a > 180.0)  a -= 360.0;
  while (a < -180.0) a += 360.0;
  return a;
}

// Prints an error forever so it can't be missed in the Serial Monitor
void halt(const char *msg) {
  while (1) {
    Serial.println(msg);
    delay(1000);
  }
}

// Wake the sensor and set a light low-pass filter
bool initMPU(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x6B);   // PWR_MGMT_1
  Wire.write(0x00);   // wake up
  if (Wire.endTransmission() != 0) return false;

  Wire.beginTransmission(addr);
  Wire.write(0x1A);   // CONFIG
  Wire.write(0x03);   // low-pass filter ~44 Hz
  Wire.endTransmission();
  return true;
}

uint8_t readWhoAmI(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x75);
  Wire.endTransmission(false);
  Wire.requestFrom((int)addr, 1);
  return Wire.available() ? Wire.read() : 0xFF;
}

// Reads accelerometer tilt angle (deg, -180..180) and gyro X rate (deg/s)
bool readMPU(uint8_t addr, float &accAngle, float &gyroX) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)addr, 14) != 14) return false;

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();                        // temperature (unused)
  int16_t gx = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();                        // gyro Y (unused)
  Wire.read(); Wire.read();                        // gyro Z (unused)
  (void)ax;

  float ayg = ay / 16384.0;   // +-2 g range
  float azg = az / 16384.0;
  accAngle = atan2(azg, ayg) * 180.0 / PI;
  gyroX = GYRO_SIGN * gx / 131.0;   // +-250 deg/s range
  return true;
}

// Blinks the LED for 3 s (hold still!), then averages readings into a baseline.
// Averages relative to the first sample so angles near +-180 don't cancel out.
bool calibrate() {
  Serial.println("Sit upright and keep still - calibrating...");
  for (int i = 0; i < 6; i++) {
    digitalWrite(LED_PIN, i % 2);
    delay(500);
  }
  digitalWrite(LED_PIN, LOW);

  float refU = 0, refL = 0, dU = 0, dL = 0, g;
  int n = 0;
  for (int i = 0; i < CAL_SAMPLES; i++) {
    float u, l = 0;
    bool ok = readMPU(ADDR_UPPER, u, g);
#if TWO_SENSORS
    ok = ok && readMPU(ADDR_LOWER, l, g);
#endif
    if (ok) {
      if (n == 0) { refU = u; refL = l; }
      dU += wrap180(u - refU);
      dL += wrap180(l - refL);
      n++;
    }
    delay(20);
  }
  if (n == 0) return false;

  angleUpper = wrap180(refU + dU / n);
  angleLower = wrap180(refL + dL / n);
#if TWO_SENSORS
  baseline = wrap180(angleUpper - angleLower);
#else
  baseline = angleUpper;
#endif

  alertOn = false;
  badSince = 0;
  lastMicros = micros();

  Serial.print("Calibration done. Baseline = ");
  Serial.println(baseline, 1);
  return true;
}

// ================== SETUP ==================
void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 5000) delay(10);
  delay(500);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BTN_PIN, INPUT_PULLUP);

  Wire.begin(SDA_PIN, SCL_PIN);

  if (!initMPU(ADDR_UPPER)) halt("Upper sensor (0x68) not responding");
  Serial.print("WHO_AM_I upper = 0x");
  Serial.println(readWhoAmI(ADDR_UPPER), HEX);

#if TWO_SENSORS
  if (!initMPU(ADDR_LOWER)) halt("Lower sensor (0x69) not responding");
  Serial.print("WHO_AM_I lower = 0x");
  Serial.println(readWhoAmI(ADDR_LOWER), HEX);
#endif

  if (!calibrate()) halt("Could not read sensors during calibration");
}

// ================== LOOP ==================
void loop() {
  // Button pressed -> recalibrate
  if (digitalRead(BTN_PIN) == LOW) {
    calibrate();
    return;
  }

  float accU, gyroU, accL = 0, gyroL = 0;
  bool ok = readMPU(ADDR_UPPER, accU, gyroU);
#if TWO_SENSORS
  ok = ok && readMPU(ADDR_LOWER, accL, gyroL);
#endif
  if (!ok) {
    Serial.println("Read error");
    delay(100);
    return;
  }

  unsigned long now = micros();
  float dt = (now - lastMicros) / 1e6;
  lastMicros = now;

  // Wrap-safe complementary filter:
  // integrate gyro, then nudge toward the accelerometer by the shortest way round
  angleUpper = wrap180(angleUpper + gyroU * dt);
  angleUpper = wrap180(angleUpper + (1.0 - ALPHA) * wrap180(accU - angleUpper));
#if TWO_SENSORS
  angleLower = wrap180(angleLower + gyroL * dt);
  angleLower = wrap180(angleLower + (1.0 - ALPHA) * wrap180(accL - angleLower));
  float measure = wrap180(angleUpper - angleLower);   // angle difference
#else
  float measure = angleUpper;                         // single angle
#endif

  // Shortest-way-round deviation from the calibrated upright (0..180)
  float deviation = fabs(wrap180(measure - baseline));

  // Threshold with hysteresis
  bool bad = alertOn ? (deviation > THRESHOLD_DEG - HYSTERESIS_DEG)
                     : (deviation > THRESHOLD_DEG);

  // Must stay bad for BAD_HOLD_MS before the LED turns on
  if (bad) {
    if (badSince == 0) badSince = millis();
    if (millis() - badSince > BAD_HOLD_MS) alertOn = true;
  } else {
    badSince = 0;
    alertOn = false;
  }

  digitalWrite(LED_PIN, alertOn ? HIGH : LOW);

  Serial.print("Upper="); Serial.print(angleUpper, 1);
#if TWO_SENSORS
  Serial.print("  Lower="); Serial.print(angleLower, 1);
  Serial.print("  Diff="); Serial.print(measure, 1);
#endif
  Serial.print("  Dev="); Serial.print(deviation, 1);
  Serial.println(alertOn ? "  BAD" : "  GOOD");

  delay(20);
}
