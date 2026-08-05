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
const unsigned long CALIBRATION_SAMPLES = 100000;

const float GX_OFFSET = 0;
const float GY_OFFSET = 0;
const float GZ_OFFSET = 0;

//======================================================
// Fixed Sampling Rate
//======================================================

const uint32_t LOOP_PERIOD_US = 5000;   // 200 Hz
uint32_t nextLoop;

//======================================================
// Helpers
//======================================================

float getAccelPitch(int16_t ax_raw, int16_t ay_raw, int16_t az_raw)
{
    float ax = (ax_raw - AX_OFFSET) * AX_SCALE;
    float ay = (ay_raw - AY_OFFSET) * AY_SCALE;
    float az = (az_raw - AZ_OFFSET) * AZ_SCALE;

    return atan2(-ax, sqrt(ay * ay + az * az)) * 180.0f / PI;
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

//======================================================
// Setup
//======================================================

void setup()
{
    Serial.begin(115200);
    while (!Serial);   // wait for native-USB boards to enumerate

    Wire.begin();
    Wire.setClock(400000);

    mpu.initialize();

    if (!mpu.testConnection())
    {
        Serial.println("# MPU6050 connection FAILED");
        while (1);
    }

    mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
    mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);
    mpu.setDLPFMode(MPU6050_DLPF_BW_42);

    delay(100);

    //--------------------------------------------------
    // Handshake: wait for PC to send 's' to start
    //--------------------------------------------------

    Serial.println("# READY - send 's' to start logging");

    while (true)
    {
        if (Serial.available() && Serial.read() == 's')
            break;
    }

    //--------------------------------------------------
    // Initial angle from accelerometer (logged once)
    //--------------------------------------------------

    int16_t ax0, ay0, az0;
    mpu.getAcceleration(&ax0, &ay0, &az0);

    Serial.println(F("=== GYRO CALIBRATION ==="));
    Serial.println(F("Keep stationary and level. Starting in 3 seconds..."));
    delay(3000);

    calibrateGyro();
    
    float initialPitch = getAccelPitch(ax0, ay0, az0);

    Serial.print("# INITIAL_PITCH=");
    Serial.println(initialPitch, 4);

    Serial.println("t_us,gyro_y,pitch_acc");

    nextLoop = micros() + LOOP_PERIOD_US;
}

//======================================================
// Main Loop - Fixed 200 Hz
//======================================================

void loop()
{
    // Wait until exactly 5 ms has elapsed
    while ((int32_t)(micros() - nextLoop) < 0);

    uint32_t now = micros();
    nextLoop += LOOP_PERIOD_US;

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
    // Compute pitch from accel + calibrated gyro rate
    //--------------------------------------------------

    float pitchAcc = getAccelPitch(ax_raw, ay_raw, az_raw);
    float gy = (gy_raw - GY_OFFSET) / 131.0f;   // deg/s

    //--------------------------------------------------
    // Output CSV row
    //--------------------------------------------------

    Serial.print(now);
    Serial.print(",");
    Serial.print(gy, 4);
    Serial.print(",");
    Serial.println(pitchAcc, 4);
}