import argparse
import sys
import time
import serial
import pandas as pd
import matplotlib.pyplot as plt


def parse_args():
    p = argparse.ArgumentParser(
        description="Log and analyze MPU6050 gyro calibration data"
    )
    p.add_argument(
        "--port",
        required=True,
        help="Serial port, e.g. COM5 or /dev/ttyUSB0",
    )
    p.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="Baud rate (must match sketch)",
    )
    p.add_argument(
        "--duration",
        type=float,
        default=30.0,
        help="How many seconds to log after logging starts",
    )
    p.add_argument(
        "--output",
        default="gyro_log.csv",
        help="Where to save the logged CSV",
    )
    return p.parse_args()


COLUMNS = [
    "time_s",
    "raw_angle_x",
    "raw_angle_y",
    "raw_angle_z",
    "cal_angle_x",
    "cal_angle_y",
    "cal_angle_z",
]


def read_serial_log(port, baud, duration, output_path):
    ser = serial.Serial(port, baud, timeout=2)
    time.sleep(2)  # Allow Arduino to reset

    print("Waiting for calibration + header from board...")

    rows = []
    logging_started = False
    start_time = None
    offsets = None

    while True:
        line = ser.readline().decode(errors="ignore").strip()

        if not line:
            continue

        print(line)

        # Save the calibration offsets
        if line.startswith("gx_offset="):
            offsets = line

        # Logging starts after this header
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
                    continue

            if time.time() - start_time >= duration:
                break

    ser.close()

    df = pd.DataFrame(rows, columns=COLUMNS)
    df.to_csv(output_path, index=False)

    print(f"\nSaved {len(df)} rows to {output_path}")

    return df, offsets


def print_offsets(offsets):
    print("\n=== GYROSCOPE CALIBRATION OFFSETS ===")

    if offsets is None:
        print("Offsets were not received from the Arduino.")
    else:
        print(offsets)


def print_stats(df):
    print("\n=== CALIBRATED ANGLE STATISTICS (per axis) ===")
    print("(Mean should stay near zero if drift is low.)")
    print(f"{'Axis':<6}{'Mean':>12}{'Std':>12}{'Min':>12}{'Max':>12}")

    for axis in ["x", "y", "z"]:
        col = f"cal_angle_{axis}"

        mean = df[col].mean()
        std = df[col].std()
        mn = df[col].min()
        mx = df[col].max()

        print(
            f"{axis.upper():<6}"
            f"{mean:>12.4f}"
            f"{std:>12.4f}"
            f"{mn:>12.4f}"
            f"{mx:>12.4f}"
        )


def plot_angles(df):
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True)

    for i, axis in enumerate(["x", "y", "z"]):
        ax = axes[i]

        ax.plot(
            df["time_s"],
            df[f"raw_angle_{axis}"],
            label="Raw",
            color="tab:red",
        )

        ax.plot(
            df["time_s"],
            df[f"cal_angle_{axis}"],
            label="Calibrated",
            color="tab:blue",
        )

        ax.set_ylabel(f"{axis.upper()} Angle (deg)")
        ax.grid(True, alpha=0.3)
        ax.legend()

    axes[-1].set_xlabel("Time (s)")

    fig.suptitle("Gyro Integrated Angle: Raw vs Calibrated")
    fig.tight_layout()

    plt.savefig("gyro_angle_comparison.png", dpi=150)
    print("\nSaved plot to gyro_angle_comparison.png")

    plt.show()


def main():
    args = parse_args()

    try:
        df, offsets = read_serial_log(
            args.port,
            args.baud,
            args.duration,
            args.output,
        )

    except serial.SerialException as e:
        print(f"Serial error: {e}")
        print("Check the port name and make sure the Serial Monitor is closed.")
        sys.exit(1)

    if df.empty:
        print("No data collected.")
        sys.exit(1)

    print_stats(df)
    print_offsets(offsets)
    plot_angles(df)


if __name__ == "__main__":
    main()