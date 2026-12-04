import argparse
import time
from pathlib import Path
import serial
import pandas as pd
import matplotlib.pyplot as plt

parser = argparse.ArgumentParser()
parser.add_argument("--port", required=True, help="e.g. COM5")
parser.add_argument("--duration", type=float, default=15)
parser.add_argument("--output", default="robot_graphs")
args = parser.parse_args()
out = Path(args.output)
out.mkdir(parents=True, exist_ok=True)
columns = ["time", "target", "acc", "gyro", "angle", "rate", "error",
           "pwm", "p_term", "i_term", "d_term", "integral", "requested_lean",
           "applied_lean", "fallen", "overruns", "telemetry_dropped"]
rows = []
with serial.Serial(args.port, 115200, timeout=0.2) as ser:
    ser.reset_input_buffer()
    print("Recording; Ctrl+C stops and saves.")
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.duration:
            raw = ser.readline()
            if not raw.endswith(b"\n"):
                continue
            try:
                row = [int(v) for v in raw.decode("ascii").strip().split(",")]
            except (ValueError, UnicodeError):
                continue
            if len(row) == len(columns):
                rows.append(row)
    except KeyboardInterrupt:
        pass
if not rows:
    raise SystemExit("No valid data. Check USART1 TX, common GND, COM port and firmware.")
df = pd.DataFrame(rows, columns=columns)
df["time"] = ((df["time"] - df["time"].iloc[0]) % (2**32)) / 1000
scaled = ["target", "acc", "gyro", "angle", "rate", "error", "p_term",
          "i_term", "d_term", "integral", "requested_lean", "applied_lean"]
df[scaled] = df[scaled].replace(-2147483647, float("nan")) / 1000
df["pwm_percent"] = df["pwm"] / 10
df.to_csv(out / "robot_data.csv", index=False)

graphs = [
    ("01_complementary_filter", "Angle estimation", "Angle (deg)", [("acc","Accelerometer"),("gyro","Integrated gyro"),("angle","Complementary filter")]),
    ("02_balancing_response", "Target vs actual angle", "Angle (deg)", [("target","Target"),("angle","Actual")]),
    ("03_angular_velocity", "Angular velocity", "Rate (deg/s)", [("rate","Gyro rate")]),
    ("04_angle_error", "Angle error", "Error (deg)", [("error","Error")]),
    ("05_motor_pwm", "Signed motor PWM command", "Signed duty command (%)", [("pwm_percent","PWM command")]),
    ("06_pid_response", "PID contributions", "PWM counts", [("p_term","P"),("i_term","I"),("d_term","D")]),
    ("07_integral_error", "Integral accumulation", "Error integral (deg s)", [("integral","Integral")]),
    ("08_forward_movement", "Forward lean reference", "Lean (deg)", [("requested_lean","Requested"),("applied_lean","Applied")]),
    ("09_safety_cutoff", "Fall detection", "State", [("fallen","Fallen")]),
    ("10_control_overruns", "Control overruns", "Count", [("overruns","Overruns")]),
    ("11_telemetry_dropped", "Dropped telemetry samples", "Count", [("telemetry_dropped","Dropped")]),
]
for filename, title, ylabel, signals in graphs:
    fig, ax = plt.subplots(figsize=(10, 5))
    for column, label in signals:
        ax.plot(df["time"], df[column], label=label)
    ax.set(title=title, xlabel="Time (s)", ylabel=ylabel)
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out / (filename + ".png"), dpi=300)
    plt.close(fig)
print(f"Saved {len(df)} samples and {len(graphs)} graphs to {out.resolve()}")