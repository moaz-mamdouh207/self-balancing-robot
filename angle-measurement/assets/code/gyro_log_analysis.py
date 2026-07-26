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