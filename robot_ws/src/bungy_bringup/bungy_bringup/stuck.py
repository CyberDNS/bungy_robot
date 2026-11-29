"""Stuck detection for the explorer (no ROS imports, unit tested).

The robot can sit in front of a gap that the global planner thinks is passable and the local
costmap thinks is too narrow: every goal behind it fails within seconds, and blocking only the goal
points does not help, because the next frontier lies behind the same gap. When several goals fail
in a row while the robot hardly moves, it is stuck: the explorer backs up, and for a while avoids
goals in the directions that failed, so it explores elsewhere first.
"""
import math


def angle_diff(a, b):
    return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)


class Stuck:
    def __init__(self, fails=3, radius=0.3, avoid_angle=math.radians(40.0), avoid_time=180.0):
        self.fails = fails              # failed goals in a row ...
        self.radius = radius            # ... while the robot stays within this radius (m)
        self.avoid_angle = avoid_angle  # half width of an avoided direction (rad)
        self.avoid_time = avoid_time    # s an avoided direction lasts
        self.origin = None              # (x, y) where the failures started
        self.goals = []                 # (x, y) of the failed goals since then
        self.sectors = []               # (x, y, bearing, until)

    def moved(self, x, y):
        """Call with the robot position regularly: moving away resets the count."""
        if self.origin is not None and math.hypot(x - self.origin[0], y - self.origin[1]) > self.radius:
            self.reset()

    def reset(self):
        self.origin = None
        self.goals = []

    def failure(self, now, x, y, goal_x, goal_y):
        """A goal failed with the robot at (x, y). True when that makes the robot stuck: the failed
        directions are then avoided until now + avoid_time and the count starts again."""
        self.moved(x, y)
        if self.origin is None:
            self.origin = (x, y)
        self.goals.append((goal_x, goal_y))
        if len(self.goals) < self.fails:
            return False
        ox, oy = self.origin
        for gx, gy in self.goals:
            self.sectors.append((ox, oy, math.atan2(gy - oy, gx - ox), now + self.avoid_time))
        self.reset()
        return True

    def avoids(self, now, x, y):
        """True if a goal at (x, y) lies in a direction that recently got the robot stuck."""
        self.sectors = [s for s in self.sectors if s[3] > now]
        for ox, oy, bearing, _ in self.sectors:
            if math.hypot(x - ox, y - oy) > self.radius and \
                    angle_diff(math.atan2(y - oy, x - ox), bearing) < self.avoid_angle:
                return True
        return False
