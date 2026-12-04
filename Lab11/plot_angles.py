import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
import math

# ==========================================
# CONFIGURATION
# ==========================================

PORT = "/dev/ttyACM0"
BAUD_RATE = 115200
WINDOW_SECONDS = 15
N = 500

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
# DATA BUFFERS
# ==========================================

t = deque(maxlen=N)
acc = deque(maxlen=N)
gyro = deque(maxlen=N)
filtered = deque(maxlen=N)
target = deque(maxlen=N)

buffer = b""
start_time = None

# ==========================================
# CREATE GRAPH
# ==========================================

fig, ax = plt.subplots(figsize=(14, 7))

l1, = ax.plot(
    [], [],
    color="red",
    label="Accelerometer",
    alpha=0.6
)

l2, = ax.plot(
    [], [],
    color="blue",
    label="Gyroscope",
    alpha=0.6
)

l3, = ax.plot(
    [], [],
    color="green",
    label="Complementary Filter",
    linewidth=2
)

l4, = ax.plot(
    [], [],
    color="black",
    label="Target Angle",
    linestyle="--",
    linewidth=2
)

ax.set_title(
    "Real-Time Robot Tilt Angle",
    fontsize=16,
    fontweight="bold"
)

ax.set_xlabel("Time (s)")
ax.set_ylabel("Angle (degrees)")
ax.legend(loc="upper right")
ax.grid(True, alpha=0.3)

ax.set_xlim(0, WINDOW_SECONDS)

fig.tight_layout()

# ==========================================
# LIVE UPDATE
# ==========================================

def update(frame):

    global buffer, start_time

    buffer += ser.read(ser.in_waiting)

    while b"\n" in buffer:

        line, buffer = buffer.split(b"\n", 1)

        try:

            values = list(
                map(
                    float,
                    line.decode().strip().split(",")
                )
            )

            if len(values) not in (16, 17):
                continue

            if not all(math.isfinite(v) for v in values):
                continue

            timestamp = values[0]

            # Handle STM32 reset
            if start_time is None or (
                t and
                timestamp < start_time + t[-1] * 1000
            ):
                start_time = timestamp

                t.clear()
                acc.clear()
                gyro.clear()
                filtered.clear()
                target.clear()

            # STM32 timestamp to seconds
            elapsed = (timestamp - start_time) / 1000.0

            # Extract angles from telemetry
            s = values[1] / 1000.0
            a = values[2] / 1000.0
            g = values[3] / 1000.0
            f = values[4] / 1000.0

            t.append(elapsed)
            acc.append(a)
            gyro.append(g)
            filtered.append(f)
            target.append(s)

        except (ValueError, UnicodeDecodeError):
            continue

    if not t:
        return l1, l2, l3, l4

    # Update graph lines
    l1.set_data(t, acc)
    l2.set_data(t, gyro)
    l3.set_data(t, filtered)
    l4.set_data(t, target)

    # Automatically adjust Y-axis
    ax.relim()
    ax.autoscale_view(
        scalex=False,
        scaley=True
    )

    # Scrolling time window
    ax.set_xlim(
        max(0, t[-1] - WINDOW_SECONDS),
        max(WINDOW_SECONDS, t[-1])
    )

    return l1, l2, l3, l4

# ==========================================
# START LIVE PLOTTING
# ==========================================

ani = FuncAnimation(
    fig,
    update,
    interval=50,
    cache_frame_data=False
)

print("LIVE ANGLE PLOTTING STARTED")
print("Close the window to stop.")

try:
    plt.show()

finally:
    ser.close()