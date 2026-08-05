#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"
#include <math.h>

MPU6050 mpu;

//======================================================
// Accelerometer Calibration
//======================================================

const float AX_OFFSET = 347.00;
const float AY_OFFSET = -6968.00;
const float AZ_OFFSET = -1922.50;

const float AX_SCALE = 0.99611;
const float AY_SCALE = 0.99327;
const float AZ_SCALE = 0.98040;

//======================================================
// Gyroscope Calibration
//======================================================
float GX_OFFSET = 0;
float GY_OFFSET = 0;
float GZ_OFFSET = 0;

const unsigned long CALIBRATION_SAMPLES = 10000;

//======================================================
// Complementary Filter
//======================================================

const float ALPHA = 0.95f;
float pitch = 0.0f;

//======================================================
// Fixed Sampling Rate
//======================================================

const uint32_t LOOP_PERIOD_US = 5000;   // 200 Hz
uint32_t nextLoop;


void setup()
{
    Serial.begin(115200);

    Wire.begin();
    Wire.setClock(400000);

    mpu.initialize();

    if (!mpu.testConnection())
    {
        Serial.println("MPU6050 connection FAILED");
        while (1);
    }

    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
    mpu.setDLPFMode(MPU6050_DLPF_BW_42);

    delay(100);

    calibrateGyro();

    nextLoop = micros() + LOOP_PERIOD_US;
}

//======================================================
// Main Loop - Fixed 200 Hz
//======================================================

void loop()
{
    // Wait until exactly 5 ms has elapsed
    while ((int32_t)(micros() - nextLoop) < 0);

    nextLoop += LOOP_PERIOD_US;

    const float dt = 0.005f;

    //--------------------------------------------------
    // Read MPU6050
    //--------------------------------------------------

    int16_t ax_raw, ay_raw, az_raw;
    int16_t gx_raw, gy_raw, gz_raw;

    mpu.getMotion6(
        &ax_raw,
        &ay_raw,
        &az_raw,
        &gx_raw,
        &gy_raw,
        &gz_raw);

    //--------------------------------------------------
    // Accelerometer
    //--------------------------------------------------

    float ax = (ax_raw - AX_OFFSET) * AX_SCALE;
    float ay = (ay_raw - AY_OFFSET) * AY_SCALE;
    float az = (az_raw - AZ_OFFSET) * AZ_SCALE;

    float pitchAcc =
        atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI;

    //--------------------------------------------------
    // Gyroscope (deg/s)
    //--------------------------------------------------

    float gy = (gy_raw - GY_OFFSET) / 131.0f;

    //--------------------------------------------------
    // Complementary Filter
    //--------------------------------------------------

    pitch = ALPHA * (pitch + gy * dt)
          + (1.0f - ALPHA) * pitchAcc;

    //--------------------------------------------------
    // Output
    //--------------------------------------------------

    Serial.println(pitch);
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

  GX_OFFSET = (float)gx_sum / CALIBRATION_SAMPLES;
  GY_OFFSET = (float)gy_sum / CALIBRATION_SAMPLES;
  GZ_OFFSET = (float)gz_sum / CALIBRATION_SAMPLES;
}