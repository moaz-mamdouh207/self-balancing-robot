#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"

MPU6050 mpu;

const int SAMPLES_PER_POSITION = 5000;
const int16_t ONE_G = 16384; // LSB per g at ±2g range

// Calibration offsets
struct AccelCal {
  float ax_offset, ay_offset, az_offset;
  float ax_scale, ay_scale, az_scale;
};

AccelCal cal;

// Storage for the 6 raw captures
long capture_ax[6], capture_ay[6], capture_az[6];

const char* positionNames[6] = {
  "Z axis UP    (board flat, normal orientation)",
  "Z axis DOWN  (flip board upside down)",
  "X axis UP    (stand board on its right edge, X pointing up)",
  "X axis DOWN  (stand board on its left edge, X pointing down)",
  "Y axis UP    (stand board on its front edge, Y pointing up)",
  "Y axis DOWN  (stand board on its back edge, Y pointing down)"
};

// What the PRIMARY axis should read at each position (the other two should read ~0)
const char  expectedAxisLetter[6] = {'Z', 'Z', 'X', 'X', 'Y', 'Y'};
const int   expectedAxisSign[6]   = {  1,  -1,   1,  -1,   1,  -1};

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Wire.begin();
  Wire.setClock(400000);

  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println(F("MPU6050 connection FAILED - check wiring/AD0"));
    while (1);
  }

  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
  mpu.setDLPFMode(MPU6050_DLPF_BW_42);

  Serial.println(F("\n=== ACCELEROMETER 6-POSITION CALIBRATION ==="));
  Serial.println(F("For each step: orient the board as described, hold it"));
  Serial.println(F("still against a flat surface, then send any character"));
  Serial.println(F("(type a letter in Serial Monitor and hit Send/Enter)."));
  Serial.println();

  for (int pos = 0; pos < 6; pos++) {
    Serial.print(F("Step "));
    Serial.print(pos + 1);
    Serial.print(F("/6: "));
    Serial.println(positionNames[pos]);
    Serial.println(F("Send any character when ready and holding still..."));

    waitForSerialInput(pos);
    Serial.println(F("Keep stationary and level. Starting in 3 seconds..."));
    delay(3000);

    Serial.println(F("Capturing..."));
    captureAverage(pos);
    Serial.println(F("done"));
  }

  calibrateAccelometer();
  printResults();
}

void loop() {
}


void waitForSerialInput(int posIndex) {
  while (Serial.available()) Serial.read(); // clear buffer

  // Build the expected-value message once, specific to this position
  int expectedVal = expectedAxisSign[posIndex] * ONE_G;
  char axisLetter = expectedAxisLetter[posIndex];

  Serial.print(F("  Expected: a"));
  Serial.print((char)tolower(axisLetter));
  Serial.print(F(" ~ "));
  Serial.print(expectedVal);
  Serial.println(F("   (other two axes ~ 0)"));

  int16_t ax, ay, az;
  unsigned long lastPrint = 0;
  const unsigned long PRINT_INTERVAL = 400; // ms - keeps output readable, not spammy

  while (!Serial.available()) {
    if (millis() - lastPrint >= PRINT_INTERVAL) {
      mpu.getAcceleration(&ax, &ay, &az);
      Serial.print(F("  live raw -> ax="));
      Serial.print(ax);
      Serial.print(F(" ay="));
      Serial.print(ay);
      Serial.print(F(" az="));
      Serial.println(az);
      delay(1000);
      lastPrint = millis();
    }
  }

  while (Serial.available()) Serial.read(); // clear whatever was sent
}

void captureAverage(int posIndex) {
  long sum_ax = 0, sum_ay = 0, sum_az = 0;
  int16_t ax, ay, az;

  // discard a few samples first to let any hand-motion settle
  for (int i = 0; i < 50; i++) {
    mpu.getAcceleration(&ax, &ay, &az);
    delay(2);
  }

  for (int i = 0; i < SAMPLES_PER_POSITION; i++) {
    mpu.getAcceleration(&ax, &ay, &az);
    sum_ax += ax;
    sum_ay += ay;
    sum_az += az;
    delay(2);
  }

  capture_ax[posIndex] = sum_ax / SAMPLES_PER_POSITION;
  capture_ay[posIndex] = sum_ay / SAMPLES_PER_POSITION;
  capture_az[posIndex] = sum_az / SAMPLES_PER_POSITION;
}

void calibrateAccelometer() {
  // Index reference:
  // 0 = Z up, 1 = Z down, 2 = X up, 3 = X down, 4 = Y up, 5 = Y down

  // X axis: use readings from positions where X was pointing up/down
  long ax_up   = capture_ax[2];
  long ax_down = capture_ax[3];

  // Y axis: use readings from positions where Y was pointing up/down
  long ay_up   = capture_ay[4];
  long ay_down = capture_ay[5];

  // Z axis: use readings from positions where Z was pointing up/down
  long az_up   = capture_az[0];
  long az_down = capture_az[1];

  // Bias = midpoint between the +1g and -1g readings
  cal.ax_offset = (ax_up + ax_down) / 2.0;
  cal.ay_offset = (ay_up + ay_down) / 2.0;
  cal.az_offset = (az_up + az_down) / 2.0;

  // Scale correction = ideal range (2g) / actual measured range
  // If sensor reads exactly +16384/-16384, scale = 1.0 (no correction needed)
  cal.ax_scale = (2.0 * ONE_G) / (float)(ax_up - ax_down);
  cal.ay_scale = (2.0 * ONE_G) / (float)(ay_up - ay_down);
  cal.az_scale = (2.0 * ONE_G) / (float)(az_up - az_down);
}

void printResults() {
  Serial.println(F("=== CALIBRATION RESULTS ==="));
  Serial.print(F("ax_offset: ")); Serial.println(cal.ax_offset, 2);
  Serial.print(F("ay_offset: ")); Serial.println(cal.ay_offset, 2);
  Serial.print(F("az_offset: ")); Serial.println(cal.az_offset, 2);
  Serial.print(F("ax_scale:  ")); Serial.println(cal.ax_scale, 5);
  Serial.print(F("ay_scale:  ")); Serial.println(cal.ay_scale, 5);
  Serial.print(F("az_scale:  ")); Serial.println(cal.az_scale, 5);
}
