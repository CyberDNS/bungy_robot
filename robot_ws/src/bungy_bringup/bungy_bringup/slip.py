"""Wheel-slip detection for the explorer (no ROS imports, unit tested).

When the robot is hung up (on a carpet edge, a door sill, a cable) the wheels keep turning: the
odometry says it drives on, but it does not move. Nothing else notices: the bumpers are free, the
ToF sensors see normal floor, and the map pose follows the odometry between SLAM corrections.

The lidar does notice: driving 15 cm towards a wall makes the wall 15 cm closer. Slip is odometry
travel straight ahead (or back) without the lidar range in that direction changing.
"""
import math
from collections import deque

import numpy as np


def sector_range(ranges, angle_min, angle_increment, centre, half_width, range_min=0.05,
                 range_max=8.0):
    """Median of the valid ranges within centre +- half_width (rad, laser frame), or None."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    d = np.abs((a - centre + math.pi) % (2.0 * math.pi) - math.pi)
    sel = r[(d <= half_width) & np.isfinite(r) & (r >= range_min) & (r <= range_max)]
    if len(sel) < 3:
        return None
    return float(np.median(sel))


class Slip:
    def __init__(self, window=3.0, min_travel=0.15, ratio=0.3, max_turn=0.3,
                 min_range=0.3, max_range=5.0):
        self.window = window            # s looked back
        self.min_travel = min_travel    # m odometry travel needed to judge
        self.ratio = ratio              # lidar change below ratio * travel = slipping
        self.max_turn = max_turn        # rad; turning changes the ranges anyway: not judged
        self.min_range = min_range      # m; closer ranges are noisy (and the bumper is there)
        self.max_range = max_range      # m; farther ranges are too sparse to trust
        self.samples = deque()          # (t, x, y, yaw, front, rear)

    def reset(self):
        self.samples.clear()

    def add(self, t, x, y, yaw, front, rear):
        """Odometry pose and the front / rear lidar ranges (None if unknown) at time t."""
        self.samples.append((t, x, y, yaw, front, rear))
        while self.samples and self.samples[0][0] < t - self.window:
            self.samples.popleft()

    def check(self):
        """'front' / 'rear' if the robot is slipping while driving that way, else None."""
        if len(self.samples) < 3:
            return None
        t0, x0, y0, yaw0, f0, r0 = self.samples[0]
        t1, x1, y1, yaw1, f1, r1 = self.samples[-1]
        if t1 - t0 < 0.7 * self.window:
            return None
        turn = abs((yaw1 - yaw0 + math.pi) % (2.0 * math.pi) - math.pi)
        if turn > self.max_turn:
            return None
        travel = (x1 - x0) * math.cos(yaw0) + (y1 - y0) * math.sin(yaw0)  # + forward
        if abs(travel) < self.min_travel:
            return None
        side, before, after = ('front', f0, f1) if travel > 0 else ('rear', r0, r1)
        if before is None or after is None:
            return None
        if not (self.min_range <= before <= self.max_range):
            return None
        closer = before - after         # how much nearer the wall in that direction came
        if closer < self.ratio * abs(travel):
            return side
        return None
