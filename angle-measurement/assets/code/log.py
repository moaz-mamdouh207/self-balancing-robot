import argparse
import csv
import threading
import time
from pathlib import Path

import numpy as np
import serial
import matplotlib.pyplot as plt


# ======================================================
# Serial capture
# ======================================================

def capture(port: str, baud: int, out_path: Path):
    ser = serial.Serial(port, baud, timeout=1)
    time.sleep(2.0)  # let the board finish reset/enumeration

    # Wait for "# READY" line before sending start
    print("Waiting for board to report READY...")
    while True:
        line = ser.readline().decode(errors="ignore").strip()
        if line:
            print(f"  {line}")
        if line.startswith("# READY"):
            break

    input("Position sensor flat and press Enter to start logging...")
    ser.write(b"s")

    # Read the init comment + header
    initial_pitch = None
    while True:
        line = ser.readline().decode(errors="ignore").strip()
        if not line:
            continue
        print(f"  {line}")
        if line.startswith("# INITIAL_PITCH="):
            initial_pitch = float(line.split("=")[1])
        if line.startswith("t_us,gyro_y,pitch_acc"):
            break

    if initial_pitch is None:
        print("Warning: never got INITIAL_PITCH line, defaulting to 0.0")
        initial_pitch = 0.0

    print(f"Initial pitch = {initial_pitch:.3f} deg")
    print("Logging... rock the sensor -45 to +45 deg. Press Enter to stop.")

    # Background thread to catch Enter key
    stop_flag = threading.Event()

    def wait_for_enter():
        input()
        stop_flag.set()

    threading.Thread(target=wait_for_enter, daemon=True).start()

    rows = []
    while not stop_flag.is_set():
        raw = ser.readline().decode(errors="ignore").strip()
        if not raw or raw.startswith("#"):
            continue
        parts = raw.split(",")
        if len(parts) != 3:
            continue
        try:
            t_us, gy, pitch_acc = float(parts[0]), float(parts[1]), float(parts[2])
        except ValueError:
            continue
        rows.append((t_us, gy, pitch_acc))

    ser.close()

    print(f"Captured {len(rows)} samples. Saving to {out_path}")
    with open(out_path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t_us", "gyro_y", "pitch_acc"])
        writer.writerows(rows)

    return initial_pitch, np.array(rows)


# ======================================================
# Filters (offline replay)
# ======================================================

def complementary(t, gyro_y, pitch_acc, initial_pitch, alpha=0.98):
    angle = np.zeros(len(t))
    angle[0] = initial_pitch
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        angle[i] = alpha * (angle[i - 1] + gyro_y[i] * dt) + (1 - alpha) * pitch_acc[i]
    return angle


class KalmanFilter1D:
    def __init__(self, Q_angle=0.001, Q_bias=0.003, R_measure=0.03):
        self.Q_angle = Q_angle
        self.Q_bias = Q_bias
        self.R_measure = R_measure

        self.angle = 0.0
        self.bias = 0.0
        self.P = np.zeros((2, 2))

    def set_angle(self, angle):
        self.angle = angle

    def update(self, new_rate, new_angle, dt):
        # Predict
        rate = new_rate - self.bias
        self.angle += dt * rate

        self.P[0, 0] += dt * (dt * self.P[1, 1] - self.P[0, 1] - self.P[1, 0] + self.Q_angle)
        self.P[0, 1] -= dt * self.P[1, 1]
        self.P[1, 0] -= dt * self.P[1, 1]
        self.P[1, 1] += self.Q_bias * dt

        # Update
        S = self.P[0, 0] + self.R_measure
        K0 = self.P[0, 0] / S
        K1 = self.P[1, 0] / S

        y = new_angle - self.angle
        self.angle += K0 * y
        self.bias += K1 * y

        P00 = self.P[0, 0]
        P01 = self.P[0, 1]
        self.P[0, 0] -= K0 * P00
        self.P[0, 1] -= K0 * P01
        self.P[1, 0] -= K1 * P00
        self.P[1, 1] -= K1 * P01

        return self.angle


def kalman(t, gyro_y, pitch_acc, initial_pitch, Q_angle=0.001, Q_bias=0.003, R_measure=0.03):
    kf = KalmanFilter1D(Q_angle, Q_bias, R_measure)
    kf.set_angle(initial_pitch)

    angle = np.zeros(len(t))
    angle[0] = initial_pitch
    for i in range(1, len(t)):
        dt = t[i] - t[i - 1]
        angle[i] = kf.update(gyro_y[i], pitch_acc[i], dt)
    return angle


# ======================================================
# Plotting
# ======================================================

def plot_results(t, pitch_acc, comp_angle, kalman_angle):
    plt.figure(figsize=(12, 6))
    plt.plot(t, pitch_acc, label="Accel-only (pitch_acc)", alpha=0.4, linewidth=1)
    plt.plot(t, comp_angle, label="Complementary filter", linewidth=1.5)
    plt.plot(t, kalman_angle, label="Kalman filter", linewidth=1.5)

    plt.xlabel("Time (s)")
    plt.ylabel("Pitch (deg)")
    plt.title("Filter comparison")
    plt.legend()
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.show()


# ======================================================
# Main
# ======================================================

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", required=True, help="Serial port, e.g. COM5 or /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--out", default="capture.csv", help="Output CSV path")
    parser.add_argument("--csv", help="Skip capture, replay an existing CSV instead")
    args = parser.parse_args()

    if args.csv:
        data = np.loadtxt(args.csv, delimiter=",", skiprows=1)
        initial_pitch = data[0, 2]  # fall back: first pitch_acc sample
    else:
        initial_pitch, rows = capture(args.port, args.baud, Path(args.out))
        data = rows

    t_us = data[:, 0]
    gyro_y = data[:, 1]
    pitch_acc = data[:, 2]

    t = (t_us - t_us[0]) / 1e6  # seconds, relative to start

    comp_angle = complementary(t, gyro_y, pitch_acc, initial_pitch, alpha=0.95)
    kalman_angle = kalman(t, gyro_y, pitch_acc, initial_pitch,
                           Q_angle=0.001, Q_bias=0.003, R_measure=0.03)

    plot_results(t, pitch_acc, comp_angle, kalman_angle)


if __name__ == "__main__":
    main()