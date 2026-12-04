import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
import csv
import math

# ==========================================
# CONFIGURATION
# ==========================================

PORT = "/dev/ttyACM0"
BAUD_RATE = 115200
WINDOW_SECONDS = 15
MAX_POINTS = 600

# ==========================================
# SERIAL CONNECTION
# ==========================================

ser = serial.Serial(
    PORT,
    BAUD_RATE,
    timeout=0
)

ser.reset_input_buffer()

# ==========================================
# DATA STORAGE
# ==========================================

columns = [
    "time",
    "target",
    "acc",
    "gyro",
    "angle",
    "rate",
    "error",
    "pwm",
    "p_term",
    "i_term",
    "d_term",
    "integral",
    "requested_lean",
    "applied_lean",
    "fallen",
    "overruns",
    "dropped"
]

data = {
    key: deque(maxlen=MAX_POINTS)
    for key in columns
}

first_time = None
rx_buffer = bytearray()

# Save measured data simultaneously

csv_file = open("live_robot_data.csv", "w", newline="")
writer = csv.writer(csv_file)
writer.writerow(columns)

# ==========================================
# CREATE LIVE PLOTTING WINDOW
# ==========================================

fig, axes = plt.subplots(
    5, 2,
    figsize=(18, 11),
    sharex=True
)

fig.suptitle(
    "SELF-BALANCING ROBOT — LIVE TELEMETRY",
    fontsize=16,
    fontweight="bold"
)

axes = axes.flatten()

plots = [
    (
        "Complementary Filter",
        "Angle (deg)",
        [
            ("acc", "Accelerometer"),
            ("gyro", "Gyroscope"),
            ("angle", "Filtered angle")
        ]
    ),
    (
        "Target vs Actual Angle",
        "Angle (deg)",
        [
            ("target", "Target"),
            ("angle", "Actual")
        ]
    ),
    (
        "Angular Velocity",
        "deg/s",
        [("rate", "Gyro rate")]
    ),
    (
        "Angle Error",
        "Error (deg)",
        [("error", "Error")]
    ),
    (
        "Motor PWM",
        "Signed duty (%)",
        [("pwm", "PWM")]
    ),
    (
        "PID Contributions",
        "PWM counts",
        [
            ("p_term", "P term"),
            ("i_term", "I term"),
            ("d_term", "D term")
        ]
    ),
    (
        "Integral Accumulation",
        "Degree-seconds",
        [("integral", "Integral")]
    ),
    (
        "Forward Movement",
        "Lean (deg)",
        [
            ("requested_lean", "Requested"),
            ("applied_lean", "Applied")
        ]
    ),
    (
        "Safety Cutoff",
        "Fall state",
        [("fallen", "Fallen")]
    ),
    (
        "Control Timing",
        "Count",
        [
            ("overruns", "Overruns"),
            ("dropped", "Dropped telemetry")
        ]
    )
]

plot_lines = []

for ax, (title, ylabel, signals) in zip(axes, plots):

    ax.set_title(title, fontweight="bold")
    ax.set_ylabel(ylabel)
    ax.set_xlabel("Time (s)")
    ax.grid(True, alpha=0.3)

    lines = {}

    for key, label in signals:

        line, = ax.plot(
            [],
            [],
            label=label,
            linewidth=1.5
        )

        lines[key] = line

    ax.legend(loc="upper right", fontsize=8)

    plot_lines.append(lines)

fig.tight_layout(
    rect=[0, 0, 1, 0.96],
    h_pad=1.8,
    w_pad=2.0
)

# ==========================================
# READ SERIAL DATA
# ==========================================

def read_serial():

    global first_time

    waiting = ser.in_waiting

    if waiting:
        rx_buffer.extend(ser.read(waiting))

    while b"\n" in rx_buffer:

        raw, _, remaining = rx_buffer.partition(b"\n")

        rx_buffer[:] = remaining

        text = raw.decode(
            "utf-8",
            errors="ignore"
        ).strip()

        values = text.split(",")

        # Support telemetry with 16 or 17 columns
        if len(values) not in (16, 17):
            continue

        try:
            values = [float(v) for v in values]
        except ValueError:
            continue

        if not all(math.isfinite(v) for v in values):
            continue

        if len(values) == 16:
            values.append(0.0)

        if first_time is None:
            first_time = values[0]

        # Convert milliseconds to seconds
        values[0] = (values[0] - first_time) / 1000.0

        # Handle STM32 reset during plotting
        if data["time"] and values[0] < data["time"][-1]:

            first_time += values[0] * 1000.0

            for buffer in data.values():
                buffer.clear()

            values[0] = 0.0

        # Restore scaled floating-point values
        for index in [
            1, 2, 3, 4, 5, 6,
            8, 9, 10, 11, 12, 13
        ]:
            values[index] /= 1000.0

        # PWM counts to signed percentage
        values[7] /= 10.0

        for key, value in zip(columns, values):
            data[key].append(value)

        writer.writerow(values)

    csv_file.flush()

# ==========================================
# UPDATE ALL GRAPHS
# ==========================================

# ==========================================
# FIXED AXIS CONFIGURATION
# ==========================================

Y_LIMITS = [
    (-90, 90),
    (-90, 90),
    (-400, 400),
    (-90, 90),
    (-40, 40),
    (-1500, 1500),
    (-50, 50),
    (-10, 10),
    (-0.1, 1.1),
    (0, 10)
]

Y_TICKS = [
    range(-90, 91, 30),
    range(-90, 91, 30),
    range(-400, 401, 200),
    range(-90, 91, 30),
    range(-40, 41, 20),
    range(-1500, 1501, 750),
    range(-50, 51, 25),
    range(-10, 11, 5),
    [0, 1],
    range(0, 11, 2)
]

# Apply fixed axes to all graphs

for i, ax in enumerate(axes):

    ax.set_ylim(*Y_LIMITS[i])
    ax.set_yticks(Y_TICKS[i])

    ax.set_xlim(0, WINDOW_SECONDS)
    ax.set_autoscale_on(False)

# ==========================================
# UPDATE ALL GRAPHS
# ==========================================

def update(frame):

    read_serial()

    if not data["time"]:
        return

    t = list(data["time"])

    current_time = t[-1]

    # Same scrolling X-axis for all graphs

    xmin = max(0, current_time - WINDOW_SECONDS)
    xmax = xmin + WINDOW_SECONDS

    for ax, lines in zip(axes, plot_lines):

        for key, line in lines.items():

            line.set_data(
                t,
                list(data[key])
            )

        ax.set_xlim(xmin, xmax)

    return [
        line
        for lines in plot_lines
        for line in lines.values()
    ]

# ==========================================
# START LIVE ANIMATION
# ==========================================

animation = FuncAnimation(
    fig,
    update,
    interval=50,
    cache_frame_data=False
)

print("LIVE PLOTTING STARTED")
print("Close the graph window to stop.")
print("Recording data to live_robot_data.csv")

try:
    plt.show()

finally:
    ser.close()
    csv_file.close()

    print("Serial connection closed.")
    print("CSV data saved.")