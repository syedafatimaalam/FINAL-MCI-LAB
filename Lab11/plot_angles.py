import serial
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from collections import deque
import time

ser = serial.Serial('/dev/ttyACM0', 115200,
                    timeout=0)

N = 500

t = deque(maxlen=N)
acc = deque(maxlen=N)
gyro = deque(maxlen=N)
filtered = deque(maxlen=N)
target = deque(maxlen=N)

start = time.monotonic()
buffer = b''

fig, ax = plt.subplots(figsize=(12, 6))

l1, = ax.plot([], [], color='red',
              label='Accelerometer', alpha=0.6)

l2, = ax.plot([], [], color='blue',
              label='Gyroscope', alpha=0.6)

l3, = ax.plot([], [], color='green',
              label='Complementary Filter', linewidth=2)

l4, = ax.plot([], [], color='black',
              label='Target Angle', linestyle='--')

ax.set_title('Real-Time Robot Tilt Angle')
ax.set_xlabel('Time (s)')
ax.set_ylabel('Angle (degrees)')
ax.legend()
ax.grid(True)


def update(frame):
    global buffer

    buffer += ser.read(ser.in_waiting)

    while b'\n' in buffer:
        line, buffer = buffer.split(b'\n', 1)

        try:
            a, g, f, s = map(
                float, line.decode().strip().split(',')
            )

            t.append(time.monotonic() - start)
            acc.append(a)
            gyro.append(g)
            filtered.append(f)
            target.append(s)

        except (ValueError, UnicodeDecodeError):
            continue

    l1.set_data(t, acc)
    l2.set_data(t, gyro)
    l3.set_data(t, filtered)
    l4.set_data(t, target)

    ax.relim()
    ax.autoscale_view()

    return l1, l2, l3, l4


ani = FuncAnimation(
    fig, update, interval=50,
    cache_frame_data=False
)

try:
    plt.show()
finally:
    ser.close()