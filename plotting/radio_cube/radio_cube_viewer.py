# Viewer for radio_cube.ino: the cube on the left, and on the right what the flight controller is getting from the
# radio and what it would do with it. no motors are connected, this is the "what WOULD happen" screen.
#   top right:    the drone from above. 4 circles = the 4 motors, bigger + redder = faster. number = % it would be sent
#   bottom right: the transmitter. throttle bar + where the joystick is
#
# setup:  pip3 install pyserial matplotlib
# run:    python3 plotting/radio_cube/radio_cube_viewer.py /dev/cu.usbmodem101   (your port: arduino-cli board list)
# close the arduino serial monitor first, only one program can hold the port at a time.

import sys
import math
import time
import serial                    # pip3 install pyserial
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

port = sys.argv[1]
ser = serial.Serial(port, 115200, timeout=1)

# restart the board so it starts fresh (re-zeroes the cube). same as cube_viewer.py
ser.dtr = False
ser.rts = True
time.sleep(0.1)
ser.rts = False

# ---- the cube, same as cube_viewer.py ----
points = [(-1, -1, -1), (-1, -1, 1), (-1, 1, -1), (-1, 1, 1), (1, -1, -1), (1, -1, 1), (1, 1, -1), (1, 1, 1),
          (1.8, 0, 0),   # front stick tip (red)
          (0, 0, 1.8)]   # top stick tip (blue)
edges = [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)]

fig = plt.figure(figsize=(12, 6))
ax = fig.add_subplot(1, 2, 1, projection="3d")
ax.set_xlim(-2, 2); ax.set_ylim(-2, 2); ax.set_zlim(-2, 2)
ax.set_box_aspect((1, 1, 1))
ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
edge_lines = [ax.plot([0, 0], [0, 0], [0, 0], color="black")[0] for _ in edges]
front_line = ax.plot([0, 0], [0, 0], [0, 0], color="red", linewidth=3)[0]
top_line = ax.plot([0, 0], [0, 0], [0, 0], color="blue", linewidth=3)[0]
cube_title = ax.set_title("")

# ---- top right: the drone from above ----
top = fig.add_subplot(2, 2, 2)
top.set_xlim(-2.2, 2.2); top.set_ylim(-2.0, 2.0); top.set_aspect("equal"); top.axis("off")
# where each motor sits, seen from above, front = up. index = motor number - 1
spots = [(1, -1), (1, 1), (-1, -1), (-1, 1)]   # M1 rear right, M2 front right, M3 rear left, M4 front left
spin = ["cw", "ccw", "ccw", "cw"]
top.plot([-1, 1], [-1, 1], color="gray"); top.plot([-1, 1], [1, -1], color="gray")  # the frame's X
top.text(0, 0.25, "FRONT", ha="center", fontsize=9, color="gray")
top.annotate("", xy=(0, 0.9), xytext=(0, 0.4), arrowprops=dict(arrowstyle="->", color="gray"))
circles, labels = [], []
for k in range(4):
    c = Circle(spots[k], 0.15, color="lightgray")
    top.add_patch(c)
    circles.append(c)
    labels.append(top.text(spots[k][0], spots[k][1] + (0.7 if spots[k][1] > 0 else -0.8), "", ha="center", fontsize=9))  # front ones label above, rear below
status = top.set_title("", fontsize=12, weight="bold")

# ---- bottom right: the transmitter ----
tx = fig.add_subplot(2, 2, 4)
tx.set_xlim(-0.6, 3.2); tx.set_ylim(-0.25, 1.15); tx.set_aspect("equal"); tx.axis("off")
tx.add_patch(Rectangle((0, 0), 0.25, 1, fill=False))       # throttle bar outline
thr_bar = Rectangle((0, 0), 0.25, 0, color="tab:orange")
tx.add_patch(thr_bar)
tx.text(0.125, -0.15, "throttle", ha="center", fontsize=9)
tx.add_patch(Rectangle((0.8, 0), 1, 1, fill=False))         # joystick box
tx.plot([1.3, 1.3], [0, 1], color="lightgray"); tx.plot([0.8, 1.8], [0.5, 0.5], color="lightgray")
stick_dot = tx.plot([1.3], [0.5], "o", color="tab:blue", markersize=12)[0]
tx.text(1.3, -0.15, "joystick (roll / pitch)", ha="center", fontsize=9)
wants = tx.text(2.0, 0.5, "", fontsize=9, va="center")

while plt.fignum_exists(fig.number):
    text = ser.readline()
    while ser.in_waiting:            # skip to the newest line so it doesn't lag
        text = ser.readline()
    parts = text.decode(errors="ignore").strip().split(",")
    if len(parts) != 18 or parts[0] != "D":
        continue                     # not a data line (calibrating..., rate:), skip
    try:
        v = [float(x) for x in parts[1:]]
    except ValueError:
        continue
    roll, pitch, yaw, thr, rs, ps, ys, armed, link = v[0:9]
    motors = v[9:13]
    want_roll, want_pitch, pps, lost = v[13:17]

    # cube: rotate the points roll, then pitch, then yaw (same as cube_viewer.py)
    cr, sr = math.cos(math.radians(roll)), math.sin(math.radians(roll))
    cp, sp = math.cos(math.radians(pitch)), math.sin(math.radians(pitch))
    cy, sy = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    moved = []
    for (x, y, z) in points:
        y1 = y * cr - z * sr; z1 = y * sr + z * cr; x1 = x
        x2 = x1 * cp + z1 * sp; z2 = -x1 * sp + z1 * cp; y2 = y1
        x3 = x2 * cy - y2 * sy; y3 = x2 * sy + y2 * cy; z3 = z2
        moved.append((x3, y3, z3))
    for k in range(len(edges)):
        a, b = edges[k]
        edge_lines[k].set_data_3d([moved[a][0], moved[b][0]], [moved[a][1], moved[b][1]], [moved[a][2], moved[b][2]])
    front_line.set_data_3d([0, moved[8][0]], [0, moved[8][1]], [0, moved[8][2]])
    top_line.set_data_3d([0, moved[9][0]], [0, moved[9][1]], [0, moved[9][2]])
    cube_title.set_text(f"roll {roll:6.1f}   pitch {pitch:6.1f}   yaw {yaw:6.1f}")

    # motors: size and color from how fast it would spin. 20% (the cap) = full size, full red
    for k in range(4):
        f = min(motors[k] / 0.20, 1)
        circles[k].set_radius(0.15 + 0.45 * f)
        circles[k].set_color((1, 1 - 0.8 * f, 1 - 0.8 * f) if motors[k] > 0 else "lightgray")
        labels[k].set_text(f"M{k + 1} {spin[k]}  {motors[k] * 100:4.1f}%")
    if not link:
        status.set_text("NO LINK  (failsafe: motors stop)"); status.set_color("red")
    elif armed:
        status.set_text(f"ARMED   radio {pps:.0f}/s, lost {lost:.0f}"); status.set_color("darkorange")
    else:
        status.set_text(f"disarmed   radio {pps:.0f}/s, lost {lost:.0f}"); status.set_color("green")

    # transmitter: 1000-2000 -> 0-1
    thr_bar.set_height((thr - 1000) / 1000)
    stick_dot.set_data([0.8 + (rs - 1000) / 1000], [(ps - 1000) / 1000])
    def word(v, pos, neg):
        return "hold" if abs(v) < 1 else f"{pos if v > 0 else neg} {abs(v):.0f} deg/s"
    wants.set_text("wants:\n" + "roll  " + word(want_roll, "right", "left") + "\n" + "pitch " + word(want_pitch, "nose down", "nose up"))

    plt.pause(0.001)
