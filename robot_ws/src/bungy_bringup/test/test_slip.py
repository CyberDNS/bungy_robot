import math

from bungy_bringup.slip import Slip, sector_range


def drive(slip, speed, wall_moves, t_end=3.0, dt=0.2, yaw=0.0, wall=2.0, rear_wall=1.5):
    """Odometry drives at speed along yaw; the walls get nearer only if wall_moves."""
    t = 0.0
    while t <= t_end + 1e-9:
        d = speed * t
        seen = d if wall_moves else 0.0
        slip.add(t, d * math.cos(yaw), d * math.sin(yaw), yaw, wall - seen, rear_wall + seen)
        t += dt


def test_real_motion_is_not_slip():
    s = Slip()
    drive(s, 0.1, wall_moves=True)
    assert s.check() is None


def test_wheels_turning_in_place_is_slip():
    s = Slip()
    drive(s, 0.1, wall_moves=False)
    assert s.check() == 'front'


def test_backwards_slip_uses_the_rear():
    s = Slip()
    drive(s, -0.1, wall_moves=False, yaw=1.0)
    assert s.check() == 'rear'


def test_too_little_travel_is_not_judged():
    s = Slip()
    drive(s, 0.02, wall_moves=False)
    assert s.check() is None


def test_turning_is_not_judged():
    s = Slip()
    for i in range(16):
        t = i * 0.2
        s.add(t, 0.1 * t, 0.0, 0.3 * t, 2.0, 1.5)   # turns 0.9 rad while driving
    assert s.check() is None


def test_no_wall_in_range_is_not_judged():
    s = Slip()
    drive(s, 0.1, wall_moves=False, wall=7.0)
    assert s.check() is None


def test_sector_range_median_and_wraparound():
    n = 360
    inc = 2 * math.pi / n                   # laser from -pi: index i is at -pi + i * inc
    ranges = [5.0] * n
    for i in range(172, 189):               # straight ahead (index 180 = 0 rad)
        ranges[i] = 1.0
    ranges[180] = float('inf')              # invalid beams are ignored
    for i in list(range(0, 6)) + list(range(354, 360)):   # straight back, across +-pi
        ranges[i] = 2.0
    assert sector_range(ranges, -math.pi, inc, 0.0, math.radians(7)) == 1.0
    assert sector_range(ranges, -math.pi, inc, math.pi, math.radians(5)) == 2.0
    assert sector_range([float('inf')] * n, -math.pi, inc, 0.0, 0.3) is None
