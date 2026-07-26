/*
  MPU6050 - Gyro-Only Calibration
  Board: Arduino Uno | Library: I2Cdevlib

  Purpose:
    Computes gyro X/Y/Z bias offsets while the robot sits perfectly
    still and level, then saves them to EEPROM so your main sketch
    can load them at boot without repeating this process.

  IMPORTANT: Set DLPF and full-scale range here to MATCH whatever
  you will use in your final balance-loop sketch. Calibration should
  always be done under the same filter/range settings you'll run with.
*/

#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"
#include <EEPROM.h>

MPU6050 mpu;

// ---- Config: must match your main sketch ----
const uint8_t GYRO_RANGE = MPU6050_GYRO_FS_250;   // ±250 deg/s -> 131 LSB/(deg/s)
const uint8_t DLPF_MODE  = MPU6050_DLPF_BW_42;    // ~42Hz, see bandwidth table

const int CALIBRATION_SAMPLES = 3000;
const int DISCARD_SAMPLES     = 200;

const int EEPROM_ADDR_GYRO = 0; // gyro offsets stored starting at EEPROM byte 0

struct GyroOffsets {
  int16_t gx;
  int16_t gy;
  int16_t gz;
  uint16_t magic; // sanity check value to confirm EEPROM has valid data
};

const uint16_t MAGIC_VALUE = 0xABCD;

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Wire.begin();
  Wire.setClock(400000);

  Serial.println(F("Initializing MPU6050..."));
  mpu.initialize();

  if (!mpu.testConnection()) {
    Serial.println(F("MPU6050 connection FAILED - check wiring/AD0"));
    while (1);
  }
  Serial.println(F("Connected."));

  mpu.setFullScaleGyroRange(GYRO_RANGE);
  mpu.setDLPFMode(DLPF_MODE);

  Serial.println(F("\n=== GYRO CALIBRATION ==="));
  Serial.println(F("Place the robot on a flat, level, stationary surface."));
  Serial.println(F("Expected: gx, gy, gz all ~0 (small residual noise is normal)."));
  Serial.println(F("Watching live raw values below - confirm they look stable"));
  Serial.println(F("(small, not drifting/jumping) before calibration begins."));
  Serial.println();

  // Show live raw gyro values for 3 seconds so the user can verify
  // the sensor is actually still before the average gets computed.
  int16_t gx, gy, gz;
  unsigned long start = millis();
  unsigned long lastPrint = 0;
  const unsigned long PRINT_INTERVAL = 400; // ms - readable, not spammy

  while (millis() - start < 3000) {
    if (millis() - lastPrint >= PRINT_INTERVAL) {
      mpu.getRotation(&gx, &gy, &gz);
      Serial.print(F("  live raw -> gx="));
      Serial.print(gx);
      Serial.print(F(" gy="));
      Serial.print(gy);
      Serial.print(F(" gz="));
      Serial.println(gz);
      lastPrint = millis();
    }
  }
  Serial.println(F("Starting calibration now..."));

  GyroOffsets offsets = calibrateGyro();

  Serial.println(F("\nCalibration complete."));
  Serial.print(F("gx_offset: ")); Serial.println(offsets.gx);
  Serial.print(F("gy_offset: ")); Serial.println(offsets.gy);
  Serial.print(F("gz_offset: ")); Serial.println(offsets.gz);

  offsets.magic = MAGIC_VALUE;
  EEPROM.put(EEPROM_ADDR_GYRO, offsets);
  Serial.println(F("Saved to EEPROM."));

  Serial.println(F("\nVerifying by re-reading EEPROM..."));
  GyroOffsets check;
  EEPROM.get(EEPROM_ADDR_GYRO, check);
  if (check.magic == MAGIC_VALUE) {
    Serial.println(F("EEPROM verified OK. You can now power off."));
  } else {
    Serial.println(F("EEPROM verification FAILED - try again."));
  }
}

void loop() {
  // Nothing here - this sketch only needs to run once per calibration.
  // Optional: live-check the offsets are good by printing corrected
  // gyro readings, confirming they hover near 0.
  int16_t gx, gy, gz;
  mpu.getRotation(&gx, &gy, &gz);

  GyroOffsets o;
  EEPROM.get(EEPROM_ADDR_GYRO, o);

  float gx_dps = (gx - o.gx) / 131.0;
  float gy_dps = (gy - o.gy) / 131.0;
  float gz_dps = (gz - o.gz) / 131.0;

  Serial.print(F("Corrected gyro (should hover ~0): "));
  Serial.print(gx_dps, 3); Serial.print(F(", "));
  Serial.print(gy_dps, 3); Serial.print(F(", "));
  Serial.println(gz_dps, 3);

  delay(100);
}

GyroOffsets calibrateGyro() {
  long gx_sum = 0, gy_sum = 0, gz_sum = 0;
  int16_t gx, gy, gz;

  for (int i = 0; i < CALIBRATION_SAMPLES + DISCARD_SAMPLES; i++) {
    mpu.getRotation(&gx, &gy, &gz);

    if (i >= DISCARD_SAMPLES) {
      gx_sum += gx;
      gy_sum += gy;
      gz_sum += gz;
    }
    delay(2);

    if (i % 500 == 0) Serial.print(F(".")); // progress indicator
  }

  GyroOffsets result;
  result.gx = gx_sum / CALIBRATION_SAMPLES;
  result.gy = gy_sum / CALIBRATION_SAMPLES;
  result.gz = gz_sum / CALIBRATION_SAMPLES;
  return result;
}
