# Initial Configuration

Before logging or fusing any data, the sensor's connection is verified and
its measurement ranges and onboard filtering are set explicitly rather
than left at default values.

```cpp
#include "I2Cdev.h"
#include "MPU6050.h"
#include "Wire.h"

MPU6050 mpu;

void setup() {
  Serial.begin(115200);

  // ---- I2C init ----
  Wire.begin();          // Uno fixed pins: A4=SDA, A5=SCL
  Wire.setClock(400000); // 400kHz fast mode I2C (MPU6050 supports this)

  Serial.println(F("Initializing MPU6050..."));
  mpu.initialize();      // wakes device (clears sleep bit), sets clock source to gyro PLL internally

  // Verify connection
  if (mpu.testConnection()) {
    Serial.println(F("MPU6050 connection successful"));
  } else {
    Serial.println(F("MPU6050 connection FAILED - check wiring/AD0"));
    while (1); // halt
  }

  // ---- Configure ranges (do this before calibration so offsets match units) ----
  mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);   // ±250 deg/s -> 131 LSB/(deg/s)
  mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);   // ±2g        -> 16384 LSB/g

  // ---- Configure DLPF (digital low pass filter) ----
  // MPU6050_DLPF_BW_42 gives ~44Hz accel / 42Hz gyro bandwidth, ~4.9ms delay
  // Good starting point for a balance loop - filters vibration without too much lag
  mpu.setDLPFMode(MPU6050_DLPF_BW_42);
}
```

## Line-by-line

| Line | What it does |
|------|---------------|
| `mpu.initialize();` | Wakes the MPU6050 from sleep mode (it powers on asleep by default) and sets its internal clock source to the gyroscope's PLL, which is more stable than the internal 8 MHz oscillator. Must run before any other config or read calls. |
| `mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_250);` | Sets the gyroscope's measurement range to ±250 °/s, giving the highest available resolution (131 LSB per °/s). See rationale below. |
| `mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_2);` | Sets the accelerometer's measurement range to ±2 g, giving the highest available resolution (16384 LSB per g). See rationale below. |
| `mpu.setDLPFMode(MPU6050_DLPF_BW_42);` | Enables the onboard digital low-pass filter at a ~42 Hz (gyro) / ~44 Hz (accel) cutoff, adding ~4.9 ms of delay in exchange for filtering out high-frequency vibration/noise. See rationale below. |

!!! note "Why ±250 °/s for the gyro?"
    The MPU6050 gyro supports ±250 / ±500 / ±1000 / ±2000 °/s. A balancing
    robot's tilt rate rarely approaches even 250 °/s during normal
    stabilization — it mostly makes small, fast corrections. Picking the
    **narrowest range** gives the **highest resolution** (131 LSB per °/s,
    vs. only ~16 LSB per °/s at ±2000 °/s), which matters directly for
    angle-integration accuracy since more resolution means less
    quantization error accumulating over time.

!!! note "Why ±2 g for the accelerometer?"
    The MPU6050 accelerometer supports ±2 / ±4 / ±8 / ±16 g. On a
    self-balancing robot, gravity (1 g) dominates the reading — the robot
    is mostly upright with only small tilt angles, so the measured
    acceleration vector rarely exceeds ~1–1.5 g even with some jerk from
    motor moves or vibration. Picking the **narrowest range** gives the
    **highest resolution** (16384 LSB per g, vs. only 2048 LSB per g at
    ±16 g), which improves the precision of the tilt angle derived from
    the accelerometer (`atan2` of the gravity components) and reduces
    quantization noise in any complementary/Kalman filter fusing it with
    the gyro.

!!! note "Why DLPF at 42 Hz?"
    The Digital Low-Pass Filter trades off noise rejection against latency.
    A wide-open filter passes motor vibration and high-frequency mechanical
    noise straight into the angle estimate; a very aggressive filter kills
    noise but delays the signal enough to destabilize a fast control loop.
    `DLPF_BW_42` (42 Hz cutoff) is a middle-ground setting: enough
    smoothing to suppress vibration noise from the motors/chassis, while
    keeping latency low enough for a real-time balance loop.