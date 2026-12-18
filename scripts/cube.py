#!/usr/bin/env python3
"""
3D cube driven by roll / pitch / yaw (degrees).

  python cube.py                 demo: fake motion, no hardware

Axes: x forward (red), y left (green), z up (blue). Angles are applied
yaw (about z) -> pitch (about y) -> roll (about x), all right-handed:
positive yaw turns left, positive pitch tips the nose down, positive roll
turns +y toward +z. The IMU axes must match (x forward, z up).
"""

import math
import sys
import time

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

RATE_HZ = 100.0  # sensor sample rate, used as dt for the gyro integration


def rotation_matrix(roll, pitch, yaw):
    """Angles in degrees -> 3x3 rotation matrix."""
    r, p, y = np.radians([roll, pitch, yaw])
    Rx = [[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]]
    Ry = [[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]]
    Rz = [[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]]
    return np.array(Rz) @ np.array(Ry) @ np.array(Rx)


# -------------------------------------------------------------------- cube
VERTS = 0.5 * np.array(
    [[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float
)
FACES = [
    [0, 1, 3, 2],
    [4, 5, 7, 6],  # back (-x), front (+x)
    [0, 1, 5, 4],
    [2, 3, 7, 6],  # left (-y), right (+y)
    [0, 2, 6, 4],
    [1, 3, 7, 5],
]  # bottom (-z), top (+z)
COLORS = [
    "#999999",
    "#ff8c42",
    "#888888",
    "#888888",
    "#555555",
    "#4da6ff",
]  # front = orange, top = blue


class CubeView:
    def __init__(self):
        self.fig = plt.figure(figsize=(6, 6))
        self.ax = self.fig.add_subplot(projection="3d")
        self.ax.set(
            xlim=(-1.5, 1.5),
            ylim=(-1.5, 1.5),
            zlim=(-1.5, 1.5),
            xlabel="x",
            ylabel="y",
            zlabel="z",
        )
        self.ax.set_box_aspect((1, 1, 1))
        self.poly = Poly3DCollection(
            [VERTS[f] for f in FACES], facecolors=COLORS, edgecolors="k", alpha=0.9
        )
        self.ax.add_collection3d(self.poly)
        self.arrows = [
            self.ax.plot([0, 0], [0, 0], [0, 0], color=c, lw=3)[0] for c in "rgb"
        ]

    def update(self, roll, pitch, yaw):
        R = rotation_matrix(roll, pitch, yaw)
        v = VERTS @ R.T
        self.poly.set_verts([v[f] for f in FACES])
        for i, line in enumerate(self.arrows):
            tip = 1.4 * R[:, i]
            line.set_data_3d([0, tip[0]], [0, tip[1]], [0, tip[2]])
        self.ax.set_title(f"roll {roll:6.1f}   pitch {pitch:6.1f}   yaw {yaw:6.1f}")


# -------------------------------------------------------------------- main
def main():
    view = CubeView()
    angles = (0.0, 0.0, 0.0)
    t0 = time.time()

    def frame(_):
        t = time.time() - t0
        angles = (180 * math.sin(2 * t), 0, 0)  # demo
        view.update(*angles)  # this is the update line !!

    anim = FuncAnimation(view.fig, frame, interval=30, cache_frame_data=False)
    plt.show()


if __name__ == "__main__":
    main()
