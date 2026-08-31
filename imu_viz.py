#!/usr/bin/env python3
"""
Live IMU visualizer for the Waveshare ESP32-S3 / RP2350 Touch-LCD-3.49 boards.

Reads the firmware's CSV telemetry over the USB serial port and shows:
  - scrolling accelerometer and gyroscope plots
  - a 3D board that rotates the way the real board does

Wire format produced by the firmware (integers, milli-units):
    I,<n>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>,<temp>

Usage:
    python imu_viz.py --list
    python imu_viz.py --port COM6
    python imu_viz.py --port COM6 --alpha 0.98 --history 500

Install once:
    pip install pyserial pyqtgraph PyQt5 PyOpenGL numpy
"""

import argparse
import math
import sys
import threading
import time
from collections import deque
from queue import Queue, Empty

import numpy as np
import serial
import serial.tools.list_ports
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.Qt import QtCore, QtWidgets


# --------------------------------------------------------------------------
# serial reader
# --------------------------------------------------------------------------
class Reader(threading.Thread):
    """Reads CSV lines on a background thread and posts samples to a queue.

    Kept off the GUI thread so a stalled or noisy port can never freeze the
    window -- the same producer/consumer split we would use on the firmware
    side with a k_msgq.
    """

    def __init__(self, port, baud, out_queue):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.q = out_queue
        self.running = True
        self.banner = []

    def run(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=1)
        except serial.SerialException as e:
            print(f"[serial] cannot open {self.port}: {e}")
            self.q.put(("error", str(e)))
            return

        print(f"[serial] open {self.port} @ {self.baud}")
        # Nudge a USB-CDC device that only starts talking once DTR is asserted.
        try:
            ser.dtr = True
        except Exception:
            pass

        while self.running:
            try:
                raw = ser.readline()
            except serial.SerialException as e:
                print(f"[serial] lost port: {e}")
                self.q.put(("error", str(e)))
                return
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue

            if not line.startswith("I,"):
                # banner ('#...'), Zephyr log output, boot ROM noise
                print(f"[dev] {line}")
                continue

            parts = line.split(",")
            if len(parts) != 9:
                continue
            try:
                vals = [int(p) for p in parts[1:]]
            except ValueError:
                continue

            n = vals[0]
            ax, ay, az = (v / 1000.0 for v in vals[1:4])   # m/s^2
            gx, gy, gz = (v / 1000.0 for v in vals[4:7])   # rad/s
            temp = vals[7] / 1000.0                        # degC
            self.q.put(("sample", (n, ax, ay, az, gx, gy, gz, temp)))

        ser.close()


# --------------------------------------------------------------------------
# orientation: complementary filter
# --------------------------------------------------------------------------
class Complementary:
    """Fuses gyro (fast, drifts) with accel (slow, absolute) for roll/pitch.

    roll/pitch are corrected against gravity, so they stay honest forever.
    yaw is pure gyro integration -- gravity says nothing about heading, so it
    drifts. Correcting yaw needs a magnetometer, which this board does not have.
    """

    def __init__(self, alpha=0.98):
        self.alpha = alpha
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.t_last = None

    def update(self, ax, ay, az, gx, gy, gz, now):
        if self.t_last is None:
            self.t_last = now
            return
        dt = now - self.t_last
        self.t_last = now
        if dt <= 0 or dt > 0.5:      # first sample, or we were paused
            return

        # Absolute reference from the gravity vector.
        roll_acc = math.atan2(ay, az)
        pitch_acc = math.atan2(-ax, math.sqrt(ay * ay + az * az))

        a = self.alpha
        self.roll = a * (self.roll + gx * dt) + (1 - a) * roll_acc
        self.pitch = a * (self.pitch + gy * dt) + (1 - a) * pitch_acc
        self.yaw += gz * dt          # unreferenced: expect slow drift

    @property
    def degrees(self):
        return (math.degrees(self.roll),
                math.degrees(self.pitch),
                math.degrees(self.yaw))


# --------------------------------------------------------------------------
# a board-shaped box for the 3D view
# --------------------------------------------------------------------------
def board_mesh(length=8.0, width=4.5, thick=0.35):
    """Cuboid roughly the proportions of the 3.49" board.

    The top face is a different colour so orientation is unambiguous -- a
    uniform box looks identical upside down.
    """
    lx, ly, lz = length / 2, width / 2, thick / 2
    verts = np.array([
        [-lx, -ly, -lz], [lx, -ly, -lz], [lx, ly, -lz], [-lx, ly, -lz],
        [-lx, -ly,  lz], [lx, -ly,  lz], [lx, ly,  lz], [-lx, ly,  lz],
    ], dtype=np.float32)

    faces = np.array([
        [0, 1, 2], [0, 2, 3],      # bottom
        [4, 6, 5], [4, 7, 6],      # top
        [0, 4, 5], [0, 5, 1],      # -Y side
        [2, 6, 7], [2, 7, 3],      # +Y side
        [1, 5, 6], [1, 6, 2],      # +X side (front edge)
        [0, 3, 7], [0, 7, 4],      # -X side
    ], dtype=np.int32)

    dark = (0.15, 0.18, 0.22, 1.0)     # PCB underside
    screen = (0.20, 0.65, 0.95, 1.0)   # "display" face, top
    edge = (0.35, 0.38, 0.44, 1.0)
    front = (0.95, 0.55, 0.20, 1.0)    # +X, so you can see which way is forward

    colors = np.array([
        dark, dark,
        screen, screen,
        edge, edge,
        edge, edge,
        front, front,
        edge, edge,
    ], dtype=np.float32)

    return gl.MeshData(vertexes=verts, faces=faces, faceColors=colors)


# --------------------------------------------------------------------------
# main window
# --------------------------------------------------------------------------
class Window(QtWidgets.QWidget):
    def __init__(self, queue, history=500, alpha=0.98):
        super().__init__()
        self.q = queue
        self.n = history
        self.filter = Complementary(alpha)

        self.setWindowTitle("Waveshare 3.49 IMU — live")
        self.resize(1280, 720)

        self.t = deque(maxlen=history)
        self.acc = [deque(maxlen=history) for _ in range(3)]
        self.gyr = [deque(maxlen=history) for _ in range(3)]
        self.samples = 0
        self.t0 = time.time()
        self.last_rate_t = self.t0
        self.last_rate_n = 0
        self.rate = 0.0
        self.temp = 0.0

        layout = QtWidgets.QHBoxLayout(self)

        # ---- left: scrolling plots -------------------------------------
        plots = pg.GraphicsLayoutWidget()
        pg.setConfigOptions(antialias=True)
        layout.addWidget(plots, stretch=3)

        pen = [pg.mkPen("#e6544d", width=2),
               pg.mkPen("#4fbf6a", width=2),
               pg.mkPen("#4d94e6", width=2)]

        self.p_acc = plots.addPlot(row=0, col=0, title="accelerometer (m/s²)")
        self.p_acc.addLegend(offset=(-10, 10))
        self.p_acc.showGrid(x=True, y=True, alpha=0.25)
        self.p_acc.setYRange(-20, 20)
        self.c_acc = [self.p_acc.plot(pen=pen[i], name=lbl)
                      for i, lbl in enumerate(("x", "y", "z"))]

        self.p_gyr = plots.addPlot(row=1, col=0, title="gyroscope (rad/s)")
        self.p_gyr.addLegend(offset=(-10, 10))
        self.p_gyr.showGrid(x=True, y=True, alpha=0.25)
        self.p_gyr.setYRange(-5, 5)
        self.p_gyr.setXLink(self.p_acc)
        self.c_gyr = [self.p_gyr.plot(pen=pen[i], name=lbl)
                      for i, lbl in enumerate(("x", "y", "z"))]

        # ---- right: 3D board -------------------------------------------
        right = QtWidgets.QVBoxLayout()
        layout.addLayout(right, stretch=2)

        self.view = gl.GLViewWidget()
        self.view.setCameraPosition(distance=18, elevation=22, azimuth=35)
        right.addWidget(self.view, stretch=1)

        grid = gl.GLGridItem()
        grid.setSize(20, 20)
        grid.setSpacing(1, 1)
        grid.translate(0, 0, -3)
        self.view.addItem(grid)

        self.view.addItem(gl.GLAxisItem(size=pg.Vector(6, 6, 6)))

        self.board = gl.GLMeshItem(meshdata=board_mesh(), smooth=False,
                                   drawEdges=True, edgeColor=(0, 0, 0, 1))
        self.view.addItem(self.board)

        self.label = QtWidgets.QLabel("waiting for data…")
        self.label.setStyleSheet(
            "font-family: Consolas, monospace; font-size: 13px; padding: 6px;")
        right.addWidget(self.label)

        btn = QtWidgets.QPushButton("Zero yaw")
        btn.clicked.connect(self.zero_yaw)
        right.addWidget(btn)

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.tick)
        self.timer.start(16)          # ~60 fps redraw, independent of data rate

    def zero_yaw(self):
        self.filter.yaw = 0.0

    def tick(self):
        got = 0
        # Drain everything the reader produced since the last frame, so the
        # filter sees every sample even though we only redraw at 60 fps.
        while True:
            try:
                kind, payload = self.q.get_nowait()
            except Empty:
                break
            if kind == "error":
                self.label.setText(f"serial error: {payload}")
                continue
            _, ax, ay, az, gx, gy, gz, temp = payload
            now = time.time()
            self.filter.update(ax, ay, az, gx, gy, gz, now)
            self.t.append(now - self.t0)
            for d, v in zip(self.acc, (ax, ay, az)):
                d.append(v)
            for d, v in zip(self.gyr, (gx, gy, gz)):
                d.append(v)
            self.temp = temp
            self.samples += 1
            got += 1

        if got == 0:
            return

        t = np.fromiter(self.t, dtype=float)
        for c, d in zip(self.c_acc, self.acc):
            c.setData(t, np.fromiter(d, dtype=float))
        for c, d in zip(self.c_gyr, self.gyr):
            c.setData(t, np.fromiter(d, dtype=float))

        roll, pitch, yaw = self.filter.degrees
        tr = pg.Transform3D()
        tr.rotate(yaw, 0, 0, 1)
        tr.rotate(pitch, 0, 1, 0)
        tr.rotate(roll, 1, 0, 0)
        self.board.setTransform(tr)

        now = time.time()
        if now - self.last_rate_t >= 0.5:
            self.rate = (self.samples - self.last_rate_n) / (now - self.last_rate_t)
            self.last_rate_t = now
            self.last_rate_n = self.samples

        self.label.setText(
            f"roll  {roll:+7.1f}°\n"
            f"pitch {pitch:+7.1f}°\n"
            f"yaw   {yaw:+7.1f}°   (gyro only — drifts)\n"
            f"temp  {self.temp:6.1f} °C\n"
            f"rate  {self.rate:6.1f} Hz   samples {self.samples}")


def pick_port(requested):
    ports = list(serial.tools.list_ports.comports())
    if requested:
        return requested
    if not ports:
        print("No serial ports found. Plug the board in, or pass --port.")
        sys.exit(1)
    if len(ports) == 1:
        print(f"Auto-selected {ports[0].device} ({ports[0].description})")
        return ports[0].device
    print("Multiple ports found — choose one with --port:")
    for p in ports:
        print(f"  {p.device:10s} {p.description}")
    sys.exit(1)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. COM6 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200,
                    help="ignored by USB CDC / USB-Serial-JTAG, kept for real UARTs")
    ap.add_argument("--history", type=int, default=500, help="samples kept on screen")
    ap.add_argument("--alpha", type=float, default=0.98,
                    help="complementary filter weight: higher trusts the gyro more")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    args = ap.parse_args()

    if args.list:
        for p in serial.tools.list_ports.comports():
            print(f"{p.device:10s} {p.description}")
        return

    port = pick_port(args.port)

    q = Queue()
    reader = Reader(port, args.baud, q)
    reader.start()

    app = pg.mkQApp("IMU")
    win = Window(q, history=args.history, alpha=args.alpha)
    win.show()
    app.exec()

    reader.running = False


if __name__ == "__main__":
    main()
