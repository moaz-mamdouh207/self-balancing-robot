# Gyro Calibration

**How it works:** with the robot held stationary, `calibrateGyro()` takes
3000 raw gyro samples (discarding the first 200 to let readings settle),
averages them per axis, and stores the result as `gx_offset`, `gy_offset`,
`gz_offset`. Every subsequent reading has this bias subtracted before
being converted to °/s and integrated into an angle — this is what turns
"raw rate" into "calibrated rate" in the log.

```cpp
void calibrateGyro() {
  long gx_sum = 0, gy_sum = 0, gz_sum = 0;
  int16_t gx, gy, gz;

  for (int i = 0; i < CALIBRATION_SAMPLES + DISCARD_SAMPLES; i++) {
    mpu.getRotation(&gx, &gy, &gz);
    if (i >= DISCARD_SAMPLES) {
      gx_sum += gx; gy_sum += gy; gz_sum += gz;
    }
    delay(2);
  }

  gx_offset = (float)gx_sum / CALIBRATION_SAMPLES;
  gy_offset = (float)gy_sum / CALIBRATION_SAMPLES;
  gz_offset = (float)gz_sum / CALIBRATION_SAMPLES;
}
```

After calibration, the sketch streams a CSV over serial with **raw** and
**calibrated** rate/angle for each axis, so the two can be compared
directly.

## Results

| Axis | Mean (offset) | Std (noise) | Min      | Max     |
|------|---------------|-------------|----------|---------|
| X    | 0.0010        | 0.0459      | -0.1404  | 0.1725  |
| Y    | 0.0005        | 0.0477      | -0.1774  | 0.1661  |
| Z    | 0.0029        | 0.0399      | -0.1296  | 0.1529  |

*Units: deg/s.* The mean is the residual offset left after calibration —
close to zero on all three axes, meaning the bias subtraction worked well.
The std is the noise floor of the sensor itself, useful later when tuning
filter gains (e.g. complementary/Kalman filter weighting).

## Raw vs. calibrated angle

![Gyro raw vs calibrated angle comparison](../assets/img/gyro_angle_comparison.png)

Because gyro angle is obtained by *integrating* rate over time, even a
tiny residual bias accumulates into significant drift — this is exactly
what the plot shows: the raw (uncalibrated) angle drifts steadily away
from zero, while the calibrated angle stays flat.

## How to run it

1. Upload `mpu6050_gyro_log.ino` to the Arduino Uno and wire the MPU6050
   as described in [Tools](../tools.md#mpu6050).
2. On your PC, install the Python dependencies:
   ```bash
   pip install pyserial pandas matplotlib
   ```
3. Keep the robot/board perfectly still, then run:
   ```bash
   python gyro_log_analysis.py --port COM5 --duration 30
   ```
   (replace `COM5` with your board's serial port, e.g. `/dev/ttyUSB0` on
   Linux/macOS)
4. The script waits for the on-board calibration to finish, then logs the
   incoming CSV for `--duration` seconds. It:
    - saves the raw log to `gyro_log.csv`
    - prints the calibrated-rate statistics table shown above
    - plots raw vs. calibrated angle per axis and saves it to
      `gyro_angle_comparison.png`

## Full Source Code

??? example "Show `mpu6050_gyro_log.ino` (click to expand)"

    ```cpp
    /*
      MPU6050 - Gyro Calibration + Raw vs Calibrated Angle Logger
      Board: Arduino Uno | Library: I2Cdevlib

      Flow:
        1. Calibrates gyro bias (stationary, same as before).
        2. Streams CSV over Serial: time, raw rate, calibrated rate,
           raw integrated angle (no offset correction), and calibrated
           integrated angle (offset corrected) - for X, Y, Z.

      Pair this with gyro_log_analysis.py to log, plot, and get statistics.

      IMPORTANT: keep the robot/board stationary for the whole log if you
      want to see pure drift behavior (moving it is fine too, just makes
      the raw-vs-calibrated comparison less clean to read).
    */

    #include "I2Cdev.h"
    #include "MPU6050.h"
    #include "Wire.h"

    MPU6050 mpu;

    // ---- Config ----
    const uint8_t GYRO_RANGE = MPU6050_GYRO_FS_250; // ±250 deg/s -> 131 LSB/(deg/s)
    const uint8_t DLPF_MODE  = MPU6050_DLPF_BW_42;

    const int CALIBRATION_SAMPLES = 3000;
    const int DISCARD_SAMPLES     = 200;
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

      mpu.setFullScaleGyroRange(GYRO_RANGE);
      mpu.setDLPFMode(DLPF_MODE);

      Serial.println(F("=== GYRO CALIBRATION ==="));
      Serial.println(F("Keep stationary and level. Starting in 3 seconds..."));
      delay(3000);

      calibrateGyro();

      Serial.print(F("gx_offset=")); Serial.print(gx_offset, 3);
      Serial.print(F(" gy_offset=")); Serial.print(gy_offset, 3);
      Serial.print(F(" gz_offset=")); Serial.println(gz_offset, 3);

      Serial.println(F("=== STARTING LOG ==="));
      Serial.println(F("time_s,raw_rate_x,raw_rate_y,raw_rate_z,cal_rate_x,cal_rate_y,cal_rate_z,raw_angle_x,raw_angle_y,raw_angle_z,cal_angle_x,cal_angle_y,cal_angle_z"));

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
      Serial.print(raw_rate_x, 4); Serial.print(",");
      Serial.print(raw_rate_y, 4); Serial.print(",");
      Serial.print(raw_rate_z, 4); Serial.print(",");
      Serial.print(cal_rate_x, 4); Serial.print(",");
      Serial.print(cal_rate_y, 4); Serial.print(",");
      Serial.print(cal_rate_z, 4); Serial.print(",");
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

      for (int i = 0; i < CALIBRATION_SAMPLES + DISCARD_SAMPLES; i++) {
        mpu.getRotation(&gx, &gy, &gz);
        if (i >= DISCARD_SAMPLES) {
          gx_sum += gx;
          gy_sum += gy;
          gz_sum += gz;
        }
        delay(2);
      }

      gx_offset = (float)gx_sum / CALIBRATION_SAMPLES;
      gy_offset = (float)gy_sum / CALIBRATION_SAMPLES;
      gz_offset = (float)gz_sum / CALIBRATION_SAMPLES;
    }
    ```

??? example "Show `gyro_log_analysis.py` (click to expand)"

    ```python
    """
    Gyro Calibration Log Analyzer
    ------------------------------
    Reads the CSV stream produced by mpu6050_gyro_log.ino over serial,
    logs it to a CSV file, then:
      - Prints per-axis statistics (mean/offset, std, min, max) using the
        CALIBRATED RATE columns (this tells you how good your calibration
        residual and noise floor actually are).
      - Plots raw vs calibrated ANGLE over time for each axis, so you can
        visually see how much less the calibrated angle drifts.

    Usage:
        python gyro_log_analysis.py --port COM5 --duration 60
        python gyro_log_analysis.py --port /dev/ttyUSB0 --duration 30 --baud 115200

    Requires: pyserial, pandas, matplotlib
        pip install pyserial pandas matplotlib
    """

    import argparse
    import sys
    import time
    import serial
    import pandas as pd
    import matplotlib.pyplot as plt


    def parse_args():
        p = argparse.ArgumentParser(description="Log and analyze MPU6050 gyro calibration data")
        p.add_argument("--port", required=True, help="Serial port, e.g. COM5 or /dev/ttyUSB0")
        p.add_argument("--baud", type=int, default=115200, help="Baud rate (must match sketch)")
        p.add_argument("--duration", type=float, default=30.0, help="How many seconds to log after logging starts")
        p.add_argument("--output", default="gyro_log.csv", help="Where to save the raw logged CSV")
        return p.parse_args()


    COLUMNS = [
        "time_s",
        "raw_rate_x", "raw_rate_y", "raw_rate_z",
        "cal_rate_x", "cal_rate_y", "cal_rate_z",
        "raw_angle_x", "raw_angle_y", "raw_angle_z",
        "cal_angle_x", "cal_angle_y", "cal_angle_z",
    ]


    def read_serial_log(port, baud, duration, output_path):
        ser = serial.Serial(port, baud, timeout=2)
        time.sleep(2)  # allow board to reset after serial port opens

        print("Waiting for calibration + header from board...")
        rows = []
        logging_started = False
        start_time = None

        while True:
            line = ser.readline().decode(errors="ignore").strip()
            if not line:
                continue

            print(line)  # echo everything so you can see calibration offsets etc.

            if line.startswith("time_s,"):
                logging_started = True
                start_time = time.time()
                continue

            if logging_started:
                parts = line.split(",")
                if len(parts) == len(COLUMNS):
                    try:
                        rows.append([float(x) for x in parts])
                    except ValueError:
                        continue  # skip malformed line

                if time.time() - start_time >= duration:
                    break

        ser.close()

        df = pd.DataFrame(rows, columns=COLUMNS)
        df.to_csv(output_path, index=False)
        print(f"\nSaved {len(df)} rows to {output_path}")
        return df


    def print_stats(df):
        print("\n=== CALIBRATED RATE STATISTICS (per axis) ===")
        print("(mean = residual offset remaining after calibration, ideally near 0)")
        print(f"{'Axis':<6}{'Mean(offset)':>14}{'Std(noise)':>14}{'Min':>10}{'Max':>10}")

        for axis in ["x", "y", "z"]:
            col = f"cal_rate_{axis}"
            mean = df[col].mean()
            std = df[col].std()
            mn = df[col].min()
            mx = df[col].max()
            print(f"{axis.upper():<6}{mean:>14.4f}{std:>14.4f}{mn:>10.4f}{mx:>10.4f}")

        print("\nUnits: deg/s. A well-calibrated gyro should show mean near 0.")
        print("Std tells you the noise floor - useful for tuning filter gains later.")


    def plot_angles(df):
        fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
        axis_labels = ["x", "y", "z"]

        for i, axis in enumerate(axis_labels):
            ax = axes[i]
            ax.plot(df["time_s"], df[f"raw_angle_{axis}"], label="Raw (uncalibrated)", color="tab:red", alpha=0.8)
            ax.plot(df["time_s"], df[f"cal_angle_{axis}"], label="Calibrated", color="tab:blue", alpha=0.9)
            ax.set_ylabel(f"{axis.upper()} angle (deg)")
            ax.legend(loc="upper left")
            ax.grid(True, alpha=0.3)

        axes[-1].set_xlabel("Time (s)")
        fig.suptitle("Gyro Integrated Angle: Raw vs Calibrated")
        fig.tight_layout()
        plt.savefig("gyro_angle_comparison.png", dpi=150)
        print("\nSaved plot to gyro_angle_comparison.png")
        plt.show()


    def main():
        args = parse_args()
        try:
            df = read_serial_log(args.port, args.baud, args.duration, args.output)
        except serial.SerialException as e:
            print(f"Serial error: {e}")
            print("Check the port name and that no other program (Serial Monitor) has it open.")
            sys.exit(1)

        if df.empty:
            print("No data collected - check wiring, port, and baud rate.")
            sys.exit(1)

        print_stats(df)
        plot_angles(df)


    if __name__ == "__main__":
        main()
    ```

## Downloads

<a href="../../assets/code/mpu6050_gyro_log.ino" download="mpu6050_gyro_log.ino"><code>mpu6050_gyro_log.ino</code></a>

<a href="../../assets/code/gyro_log_analysis.py" download="gyro_log_analysis.py"><code>gyro_log_analysis.py</code></a>