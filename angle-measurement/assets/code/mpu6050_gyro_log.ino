#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"

MPU6050 mpu;

const unsigned long CALIBRATION_SAMPLES = 100000;
const float GYRO_SENSITIVITY  = 131.0; // LSB per deg/s at ±250 range

// Calibration offsets (raw LSB bias)
float gx_offset = 0, gy_offset = 0, gz_offset = 0;

// Integrated angles (degrees)
float raw_angle_x = 0, raw_angle_y = 0, raw_angle_z = 0;
float cal_angle_x = 0, cal_angle_y = 0, cal_angle_z = 0;

unsigned long lastMicros;
unsigned long logStartMillis;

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

  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
  mpu.setDLPFMode(MPU6050_DLPF_BW_42);

  Serial.println(F("=== GYRO CALIBRATION ==="));
  Serial.println(F("Keep stationary and level. Starting in 3 seconds..."));
  delay(3000);

  calibrateGyro();

  Serial.print(F("gx_offset=")); Serial.print(gx_offset, 3);
  Serial.print(F(" gy_offset=")); Serial.print(gy_offset, 3);
  Serial.print(F(" gz_offset=")); Serial.println(gz_offset, 3);
  delay(3000);

  Serial.println(F("=== STARTING LOG ==="));
  Serial.println(F("time_s,raw_angle_x,raw_angle_y,raw_angle_z,cal_angle_x,cal_angle_y,cal_angle_z"));

  lastMicros = micros();
  logStartMillis = millis();
}

void loop() {
  int16_t gx, gy, gz;
  mpu.getRotation(&gx, &gy, &gz);

  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastMicros) / 1000000.0; // seconds
  lastMicros = nowMicros;

  // Raw rate (deg/s) - NO offset correction, shows true drift behavior
  float raw_rate_x = gx / GYRO_SENSITIVITY;
  float raw_rate_y = gy / GYRO_SENSITIVITY;
  float raw_rate_z = gz / GYRO_SENSITIVITY;

  // Calibrated rate (deg/s) - offset subtracted
  float cal_rate_x = (gx - gx_offset) / GYRO_SENSITIVITY;
  float cal_rate_y = (gy - gy_offset) / GYRO_SENSITIVITY;
  float cal_rate_z = (gz - gz_offset) / GYRO_SENSITIVITY;

  // Integrate both to get angle
  raw_angle_x += raw_rate_x * dt;
  raw_angle_y += raw_rate_y * dt;
  raw_angle_z += raw_rate_z * dt;

  cal_angle_x += cal_rate_x * dt;
  cal_angle_y += cal_rate_y * dt;
  cal_angle_z += cal_rate_z * dt;

  float time_s = (millis() - logStartMillis) / 1000.0;

  Serial.print(time_s, 4); Serial.print(",");
  Serial.print(raw_angle_x, 4); Serial.print(",");
  Serial.print(raw_angle_y, 4); Serial.print(",");
  Serial.print(raw_angle_z, 4); Serial.print(",");
  Serial.print(cal_angle_x, 4); Serial.print(",");
  Serial.print(cal_angle_y, 4); Serial.print(",");
  Serial.println(cal_angle_z, 4);

  delay(10); // ~100Hz nominal, dt is measured directly so actual rate doesn't need to be exact
}

void calibrateGyro() {
  long gx_sum = 0, gy_sum = 0, gz_sum = 0;
  int16_t gx, gy, gz;

  for (unsigned long i = 0; i < CALIBRATION_SAMPLES; i++) {
    mpu.getRotation(&gx, &gy, &gz);
    gx_sum += gx;
    gy_sum += gy;
    gz_sum += gz;
    delay(1); //Prevents reading the same sample multiple times the current  Gyroscope Output Data Rate (ODR): 1000 Hz new sample every 1ms
  }

  gx_offset = (float)gx_sum / CALIBRATION_SAMPLES;
  gy_offset = (float)gy_sum / CALIBRATION_SAMPLES;
  gz_offset = (float)gz_sum / CALIBRATION_SAMPLES;
}
