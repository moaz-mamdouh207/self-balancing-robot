#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"
#include <math.h>

MPU6050 mpu;

// ===== Calibration values =====
const float AX_OFFSET = 347.00;
const float AY_OFFSET = -6968.00;
const float AZ_OFFSET = -1922.50;

const float AX_SCALE = 0.99611;
const float AY_SCALE = 0.99327;
const float AZ_SCALE = 0.98040;

// Number of samples to average
const int SAMPLES_PER_POSITION = 5000;

// Maximum number of measurements
const int MAX_POINTS = 100;

// Storage (acts like a dictionary)
struct Measurement {
  int unitAngle;
  float mpuAngle;
};

Measurement table[MAX_POINTS];
int tableSize = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Wire.begin();
  Wire.setClock(400000);

  mpu.initialize();

  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection FAILED");
    while (1);
  }

  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);
  mpu.setDLPFMode(MPU6050_DLPF_BW_42);

  Serial.println("--------------------------------");
  Serial.println("Commands:");
  Serial.println("a<number>   Example: a30");
  Serial.println("f           Finish and print table");
  Serial.println("--------------------------------");
}

void loop() {

  if (!Serial.available())
    return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  if (cmd == "f") {
    printTable();

    while (1);
  }

  if (cmd.startsWith("a")) {

    int unitAngle = cmd.substring(1).toInt();

    Serial.print("Received angle ");
    Serial.println(unitAngle);

    Serial.println("Hold still...");
    delay(3000);
    Serial.println("collecting");
    float avgAngle = collectAverageAngle();

    if (tableSize < MAX_POINTS) {
      table[tableSize].unitAngle = unitAngle;
      table[tableSize].mpuAngle = avgAngle;
      tableSize++;
    }

    Serial.print("Average MPU angle = ");
    Serial.println(avgAngle, 4);

    Serial.println();
    Serial.println("Waiting for next command...");
  }
}

float collectAverageAngle() {

  double sum = 0;

  for (int i = 0; i < SAMPLES_PER_POSITION; i++) {

    int16_t ax_raw, ay_raw, az_raw;
    mpu.getAcceleration(&ax_raw, &ay_raw, &az_raw);

    // Apply calibration
    float ax = (ax_raw - AX_OFFSET) * AX_SCALE;
    float ay = (ay_raw - AY_OFFSET) * AY_SCALE;
    float az = (az_raw - AZ_OFFSET) * AZ_SCALE;

    // Pitch angle
    float pitch = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;

    sum += pitch;

    delay(2);
  }

  return sum / SAMPLES_PER_POSITION;
}

void printTable() {

  Serial.println();
  Serial.println("========== Calibration Table ==========");
  Serial.println("{");

  for (int i = 0; i < tableSize; i++) {

    Serial.print("  ");
    Serial.print(table[i].unitAngle);
    Serial.print(": ");
    Serial.print(table[i].mpuAngle, 5);

    if (i != tableSize - 1)
      Serial.println(",");
    else
      Serial.println();
  }

  Serial.println("}");
}