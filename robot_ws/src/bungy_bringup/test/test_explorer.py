"""Explorer reactions to the safety state (needs nav2_msgs: runs on the robot)."""
import pytest

# no module-level pytest.importorskip: ROS's launch_testing plugin imports every test file, and a
# module-level skip then ends the whole pytest run, not just this file
try:
    import rclpy
    from std_msgs.msg import String

    from bungy_bringup import explorer
except ImportError:                      # nav2_msgs missing (e.g. on the NUC)
    explorer = None

pytestmark = pytest.mark.skipif(explorer is None, reason='needs nav2_msgs (runs on the robot)')


def test_contact_events():
    text = ('front-left: drop-off, front-right: bumper+tof silent, rear-left: obstacle, '
            'rear-right: bumper silent+tof silent, rear drop-off latched (back off 8 cm, no turning)')
    assert explorer.contact_events(text) == {
        ('drop-off', 'front'), ('bumper', 'front-right'), ('obstacle', 'rear-left')}
    assert explorer.contact_events('clear') == set()
    assert explorer.contact_events('front-left: bumper (hold)') == set()


@pytest.fixture
def node():
    rclpy.init()
    try:
        n = explorer.Explorer()
        n.handled = []
        n.on_contact = lambda kind, where: n.handled.append((kind, where))
        yield n
        n.destroy_node()
    finally:
        rclpy.shutdown()


def test_obstacle_counts_only_once_it_lasts(node):
    t = [100.0]
    node.now = lambda: t[0]
    node.on_safety(String(data='front-left: obstacle'))
    node.check_obstacles()
    assert node.handled == []                       # flicker: not yet
    t[0] += 0.5
    node.on_safety(String(data='clear'))            # gone again
    t[0] += 1.0
    node.check_obstacles()
    assert node.handled == []
    node.on_safety(String(data='front-left: obstacle'))
    t[0] += 1.1
    node.check_obstacles()
    assert node.handled == [('obstacle', 'front-left')]
    t[0] += 5.0
    node.check_obstacles()
    assert node.handled == [('obstacle', 'front-left')]   # once per sighting


def test_bumper_is_immediate(node):
    node.on_safety(String(data='front-right: bumper'))
    assert node.handled == [('bumper', 'front-right')]


def test_slip_while_driving_a_goal_backs_off(node):
    t = [0.0]
    node.now = lambda: t[0]
    node.goal = {'seq': 1, 'x': 3.0, 'y': 0.0, 'handle': None, 'start': 0.0, 'home': False}
    for i in range(16):                    # odometry drives 0.3 m, the wall stays 2 m away
        t[0] = i * 0.2
        node.slip.add(t[0], 0.1 * t[0], 0.0, 0.0, 2.0, 1.5)
    node.check_slip()
    assert node.handled == [('slip', 'front')]


def test_no_slip_check_without_a_goal(node):
    for i in range(16):
        node.slip.add(i * 0.2, 0.02 * i, 0.0, 0.0, 2.0, 1.5)
    node.check_slip()
    assert node.handled == []
