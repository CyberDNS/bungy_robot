"""Bumper / drop-off latching of the safety filter, driven by calling its callbacks directly."""
import os

import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import Range  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

from bungy_bringup import hw_map  # noqa: E402
from bungy_bringup.safety_filter import SafetyFilter  # noqa: E402

HW_MAP = os.path.join(os.path.dirname(__file__), '..', 'config', 'hw_map.yaml')


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '-p', f'hw_map:={HW_MAP}'])
    try:
        n = SafetyFilter()
        yield n
        n.destroy_node()
    finally:
        rclpy.shutdown()


def feed(node, x=0.0, bumpers=(), dropoff=()):
    """All sensors alive: odometry at x, the given bumpers pressed, the given ToF see no floor."""
    odom = Odometry()
    odom.pose.pose.position.x = x
    node.on_odom(odom)
    for pos in hw_map.POSITIONS:
        node.on_bumper(pos, Bool(data=pos in bumpers))
        r = Range()
        r.range = 0.5 if pos in dropoff else node.sides[pos].floor
        for _ in range(node.p['cliff_count']):
            node.on_tof(pos, r)


def forward(node):
    cmd = Twist()
    cmd.linear.x = 0.1
    cmd.angular.z = 0.5
    out = node.filter(cmd)
    return out.linear.x, out.angular.z


def test_clear_passes(node):
    feed(node)
    assert forward(node) == (0.1, 0.5)


def test_bumper_latches_until_backed_off(node):
    feed(node, x=0.0, bumpers=('front-right',))
    assert forward(node) == (0.0, 0.5)          # forward blocked, turning allowed
    node.p['bumper_hold'] = 0.0
    feed(node, x=0.0)                           # switch sprang back
    assert forward(node) == (0.0, 0.5)          # still latched
    feed(node, x=-0.03)
    assert forward(node) == (0.0, 0.5)          # 3 cm back: not enough
    feed(node, x=-0.06)
    assert forward(node) == (0.1, 0.5)          # 6 cm back: released


def test_silent_bumpers_do_not_latch(node):
    # before the first bumper message every side reads 'bumper silent' (blocked, but not latched)
    feed(node)
    assert node.bump_latch == {'front': None, 'rear': None}


def test_dropoff_still_blocks_turning(node):
    feed(node, x=0.0, dropoff=('front-left',))
    assert forward(node) == (0.0, 0.0)
    feed(node, x=0.0)
    assert forward(node) == (0.0, 0.0)
    feed(node, x=-0.09)
    assert forward(node) == (0.1, 0.5)
