# Tools

## MPU6050

The MPU6050 is a 6-axis IMU (3-axis gyroscope + 3-axis accelerometer) used
here to measure the robot's tilt rate and orientation.

**Pinout (Arduino Uno, I2C)**

| MPU6050 Pin | Arduino Uno Pin | Notes                                   |
|-------------|------------------|------------------------------------------|
| VCC         | 5V               | Most breakout boards have an onboard regulator; check your module's rated voltage |
| GND         | GND              | Common ground                            |
| SCL         | A5               | I2C clock (Uno hardware I2C pin)         |
| SDA         | A4               | I2C data (Uno hardware I2C pin)          |
| INT         | D2 *(optional)*  | Data-ready interrupt, not used in this sketch |
| AD0         | GND              | Ties I2C address to `0x68` (default). Pull high for `0x69` if running two sensors |

!!! note "Pull-up resistors"
    Most MPU6050 breakout boards already have pull-up resistors on SDA/SCL.
    If you're wiring a bare chip, add 4.7 kΩ pull-ups to VCC.

## Library — I2Cdevlib

Communication with the MPU6050 is handled through
[I2Cdevlib](https://github.com/jrowberg/i2cdevlib), a widely used low-level
I2C device library that includes ready-made drivers for the MPU6050
(register maps, DMP helpers, etc.).

**Setup**

1. Go to the repo: `https://github.com/jrowberg/i2cdevlib`
2. Click **Code → Download ZIP** (or `git clone` it).
3. Inside the downloaded folder, go to `Arduino/`.
4. Copy these two folders into your Arduino `libraries/` directory:
    - `I2Cdev`
    - `MPU6050`
5. Restart the Arduino IDE.