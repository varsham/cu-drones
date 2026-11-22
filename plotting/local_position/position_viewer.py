# Plots where the board thinks it is in 3d, using the "x,y,z" lines (meters) local_position.ino sends over usb.
# draws the whole path as a line, with a red dot for where it is right now.
#
# run:  python3 plotting/local_position/position_viewer.py /dev/cu.usbmodem5CE51945981   (your port: arduino-cli board list)
#
# close the arduino serial monitor first, only one program can hold the port at a time.

import sys
import math
import time
import serial                    # pip3 install pyserial
import matplotlib.pyplot as plt

port = sys.argv[1]  # e.g. /dev/cu.usbmodem5CE51945981
ser = serial.Serial(port, 115200, timeout=1)

# restart the board so it starts fresh right now (re-zeroes, so the origin is when you ran this script).
# the usb chip's RTS line is wired to the esp32's reset pin: pulling it high then low = pressing the reset button
ser.dtr = False      # DTR is wired to the boot-mode pin. keep it low so the board boots our sketch, not the upload mode
ser.rts = True       # hold reset
time.sleep(0.1)
ser.rts = False      # let go, board boots

# every position we've received, so we can draw the path
xs, ys, zs = [0.0], [0.0], [0.0]

# set up the 3d plot
fig = plt.figure()
ax = fig.add_subplot(projection="3d")
ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("z (m)")
path_line = ax.plot([0], [0], [0], color="black")[0]                  # the path so far
now_dot = ax.plot([0], [0], [0], "o", color="red")[0]                  # where it is right now
ax.plot([0], [0], [0], "x", color="blue", markersize=10)                # the origin (boot position)
title = ax.set_title("")

while plt.fignum_exists(fig.number):  # keep going until the window is closed

    # get the newest position (meters)
    text = ser.readline()            # wait for one line
    while ser.in_waiting:            # the board sends faster than we draw, so skip to the newest line
        text = ser.readline()
    parts = text.decode(errors="ignore").strip().split(",")
    if len(parts) != 3:
        continue                     # not a position line (e.g. "zeroing..."), skip it
    try:
        x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
    except ValueError:
        continue                     # half a line or garbage, skip it

    xs.append(x); ys.append(y); zs.append(z)

    # redraw the path and the dot
    path_line.set_data_3d(xs, ys, zs)
    now_dot.set_data_3d([x], [y], [z])

    # zoom the axes to fit the whole path (equal on all 3 so distances look right). drift makes this grow fast
    reach = max(0.1, max(abs(v) for v in xs + ys + zs))
    ax.set_xlim(-reach, reach); ax.set_ylim(-reach, reach); ax.set_zlim(-reach, reach)

    distance = math.sqrt(x * x + y * y + z * z)
    title.set_text(f"x {x:7.3f}  y {y:7.3f}  z {z:7.3f} m   ({distance:.2f} m from origin)")
    plt.pause(0.001)  # redraw the window
