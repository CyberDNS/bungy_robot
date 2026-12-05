#!/usr/bin/env python3
"""Frontier exploration: sends Nav2 goals towards the edge of the known map until nothing is left.

  ros2 launch bungy_bringup exploration.launch.py

Reads /map (slam_toolbox), picks the best frontier (bungy_bringup.frontier) and sends it to Nav2's
navigate_to_pose. Every goal that ends (reached, failed or timed out) is blocked afterwards, so the
explorer never gets stuck on a spot it cannot see into. When no frontier is left it drives back to
where it started.

The joystick stays in charge (the robot keeps going only while you let it):
  - stick deflected: twist_mux gives the stick priority; the explorer cancels its goal and waits
    until the stick has been released for manual_resume_delay seconds, then plans again
  - B (/pause_navigation) or /e_stop: the goal is cancelled and nothing is sent until released
    (Menu resumes)

Drop-offs and bumper hits (things the lidar cannot see: stairs, low or thin objects): when
/bungy/safety_state reports one, the explorer drops the goal (a drop-off blocks it, a bump counts
as a failure: retried once), marks the spot on /bungy/hazards (PointCloud2 in the map frame, read
by the hazard layer of both costmaps so Nav2 plans around it) and backs off with Nav2's backup
behaviour (15 cm after a drop-off, 10 cm after a bump; forward with drive_on_heading for the rear).
The safety filter has already stopped the wheels by then and keeps that direction blocked until
the robot has backed off.

Goals use config/explore_bt.xml: recovery is clearing the costmaps and backing up, without Nav2's
default spin and wait.
"""
import math
import os

import rclpy
import rclpy.executors
from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import BackUp, ComputePathToPose, DriveOnHeading, FollowPath, NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

import numpy as np

from bungy_bringup import frontier
from bungy_bringup.slip import Slip, sector_range
from bungy_bringup.stuck import Stuck
from bungy_bringup.hw_map import POSITIONS

# Nav2 errors that mean "the Pi lagged", not "this spot is unreachable":
# FollowPath / ComputePathToPose TF_ERROR (stale robot pose) and the planner TIMEOUT
BUSY_ERRORS = {FollowPath.Result.TF_ERROR, ComputePathToPose.Result.TF_ERROR,
               ComputePathToPose.Result.TIMEOUT}

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def contact_events(text):
    """(kind, where) pairs from a /bungy/safety_state text such as
    "front-left: drop-off, front-right: bumper+tof silent, rear drop-off latched (...)".
    kind: 'drop-off' (where = 'front' / 'rear'), 'bumper' or 'obstacle' (where = 'front-left', ...).
    'bumper silent', 'tof silent' and 'bumper (hold)' are not contacts."""
    events = set()
    for part in (s.strip() for s in text.split(',')):
        pos, _, reasons = part.partition(': ')
        if pos not in POSITIONS:
            continue
        reasons = reasons.split('+')
        if 'drop-off' in reasons:
            events.add(('drop-off', pos.split('-')[0]))
        if 'bumper' in reasons:
            events.add(('bumper', pos))
        if 'obstacle' in reasons:
            events.add(('obstacle', pos))
    return events


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer')
        p = {
            'map_topic': '/map',
            'map_frame': 'bungy/map',
            'base_frame': 'bungy/base_link',
            'clearance': 0.20,             # m from obstacles for a cell to count as reachable
            'min_frontier_size': 0.25,     # m; shorter frontiers are ignored (noise, chair legs)
            'size_weight': 0.5,            # m of path traded for 1 m of frontier
            'blocked_radius': 0.4,         # m around finished/failed goals that is not tried again
            'hazard_radius': 0.6,          # m around a drop-off that is not used as a goal
            'goal_timeout': 90.0,          # s per goal
            'replan_period': 5.0,          # s between checks whether the goal is still a frontier
            'manual_resume_delay': 3.0,    # s after the stick is released before exploring again
            'backoff_distance': 0.15,      # m to back off from a drop-off
            'bump_backoff_distance': 0.10,  # m to back off after a bumper hit
            'backoff_speed': 0.05,         # m/s (servo minimum is 0.029)
            'scan_topic': '/scan',
            'odom_topic': '/bungy/odometry/filtered',
            'slip_detection': True,        # wheels turn but the lidar sees no motion: hung up
            'obstacle_hold': 1.0,          # s a ToF obstacle must last before it counts (rugs flicker)
            'stuck_fails': 3,              # goals failing in a row without moving = stuck
            'stuck_radius': 0.3,           # m the robot must move to count as not stuck
            'stuck_backoff_distance': 0.2,  # m to back up when stuck
            'stuck_avoid_time': 180.0,     # s the directions that failed are avoided
            'return_home': True,
            'nav_manager': 'lifecycle_manager_navigation',  # goals are sent once it reports active
            'behavior_tree': '',           # '' = config/explore_bt.xml (no spin / wait recoveries)
        }
        for name, default in p.items():
            self.declare_parameter(name, default)
        self.p = {name: self.get_parameter(name).value for name in p}
        if not self.p['behavior_tree']:
            self.p['behavior_tree'] = os.path.join(
                get_package_share_directory('bungy_bringup'), 'config', 'explore_bt.xml')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.backup = ActionClient(self, BackUp, 'backup')
        self.drive = ActionClient(self, DriveOnHeading, 'drive_on_heading')
        self.clear_local = self.create_client(ClearEntireCostmap,
                                              '/local_costmap/clear_entirely_local_costmap')
        self.nav_active_client = self.create_client(Trigger, f"/{self.p['nav_manager']}/is_active")
        self.nav_active = False
        self.nav_active_pending = False

        self.create_subscription(OccupancyGrid, self.p['map_topic'], self.on_map, LATCHED)
        self.create_subscription(Bool, '/pause_navigation', lambda m: self.on_lock('pause', m), LATCHED)
        self.create_subscription(Bool, '/e_stop', lambda m: self.on_lock('e_stop', m), LATCHED)
        self.create_subscription(Twist, '/cmd_vel_joy', self.on_joy, 10)
        self.create_subscription(String, '/bungy/safety_state', self.on_safety, 10)
        self.create_subscription(LaserScan, self.p['scan_topic'], self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.p['odom_topic'], self.on_odom, 10)
        self.hazard_pub = self.create_publisher(PointCloud2, '/bungy/hazards', LATCHED)
        self.goal_pub = self.create_publisher(PoseStamped, '/bungy/explore/goal', LATCHED)
        self.frontier_pub = self.create_publisher(PointCloud2, '/bungy/explore/frontiers', 1)

        self.grid = None
        self.locks = {'pause': False, 'e_stop': False}
        self.last_joy = -1e9
        self.contacts = set()       # current (kind, where) from the safety filter
        self.obstacle_since = {}    # where -> time a ToF obstacle was first seen (still seen)
        self.obstacle_done = set()  # where: that obstacle was handled already
        self.slip = Slip()
        self.scan_ranges = (None, None)   # latest median lidar range straight ahead / behind
        self.last_slip_sample = 0.0
        self.marks = []             # (x, y) points published on /bungy/hazards, map frame
        self.hazards = []           # (x, y) of drop-offs: no goals within hazard_radius
        self.blocked = []           # (x, y) of finished goals and goals that failed twice
        self.failed = []            # (x, y) of goals that failed once (Nav2 busy, planner timeout)
        self.retry_at = 0.0
        self.stuck = Stuck(fails=self.p['stuck_fails'], radius=self.p['stuck_radius'],
                           avoid_time=self.p['stuck_avoid_time'])
        self.home = None
        self.goal = None            # dict: seq, x, y, handle, start, home
        self.seq = 0
        self.recovering = False
        self.done = False
        self.last_replan = 0.0
        self.status = ''
        self.create_timer(1.0, self.tick)
        self.say('waiting for the map and Nav2')

    # --- helpers ---------------------------------------------------------------------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def say(self, text, warn=False):
        if text != self.status:
            self.status = text
            # two call sites: rclpy refuses to log from one line with different severities
            if warn:
                self.get_logger().warning(f'explore: {text}')
            else:
                self.get_logger().info(f'explore: {text}')

    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.p['map_frame'], self.p['base_frame'], Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def cloud(self, points):
        header = Header(frame_id=self.p['map_frame'], stamp=self.get_clock().now().to_msg())
        return point_cloud2.create_cloud_xyz32(header, [(x, y, z) for x, y, z in points])

    # --- inputs ----------------------------------------------------------------------------
    def on_map(self, msg):
        data = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        self.grid = frontier.Grid(data, msg.info.resolution,
                                  msg.info.origin.position.x, msg.info.origin.position.y)

    def on_scan(self, msg):
        # the lidar is mounted facing forward (laser_link not rotated against base_link)
        args = (msg.ranges, msg.angle_min, msg.angle_increment)
        half = math.radians(10.0)
        self.scan_ranges = (sector_range(*args, 0.0, half, msg.range_min, msg.range_max),
                            sector_range(*args, math.pi, half, msg.range_min, msg.range_max))

    def on_odom(self, msg):
        t = self.now()
        if t - self.last_slip_sample < 0.2:
            return
        self.last_slip_sample = t
        p = msg.pose.pose
        self.slip.add(t, p.position.x, p.position.y, yaw_of(p.orientation), *self.scan_ranges)

    def check_slip(self):
        """While driving a goal: wheels turning without the lidar seeing motion = hung up."""
        if not self.p['slip_detection'] or self.goal is None:
            self.slip.reset()
            return
        side = self.slip.check()
        if side:
            self.slip.reset()
            self.on_contact('slip', side)

    def on_lock(self, name, msg):
        self.locks[name] = bool(msg.data)

    def on_joy(self, msg):
        if any(abs(v) > 1e-3 for v in (msg.linear.x, msg.angular.z)):
            self.last_joy = self.now()

    def on_safety(self, msg):
        events = contact_events(msg.data)
        # a ToF obstacle (carpet edge, door sill, toy: > 17 mm above the floor) flickers on rugs,
        # so it only counts once it has lasted obstacle_hold: see check_obstacles()
        now = self.now()
        seen = {where for kind, where in events if kind == 'obstacle'}
        self.obstacle_since = {w: self.obstacle_since.get(w, now) for w in seen}
        self.obstacle_done &= seen
        events = {e for e in events if e[0] != 'obstacle'}
        # drop-offs first: they need the longer backoff, and only one backoff runs at a time
        for kind, where in sorted(events - self.contacts, key=lambda e: (e[0] != 'drop-off', e[1])):
            self.on_contact(kind, where)
        self.contacts = events

    def check_obstacles(self):
        """A ToF obstacle that lasted obstacle_hold blocks the way like a bump: mark, back off."""
        now = self.now()
        for where, since in sorted(self.obstacle_since.items()):
            if where not in self.obstacle_done and now - since >= self.p['obstacle_hold']:
                self.obstacle_done.add(where)
                self.on_contact('obstacle', where)
                return   # one backoff at a time

    def on_contact(self, kind, where):
        """A drop-off or wheel slip (where = 'front' / 'rear'), a bumper hit or a lasting ToF
        obstacle (where = 'front-left', ...).

        Marks the spot on /bungy/hazards (costmap hazard layer, so Nav2 plans around it), drops
        the goal and backs off."""
        pose = self.robot_pose()
        if pose is None:
            return
        x, y, yaw = pose
        side = where.split('-')[0]
        sign = 1.0 if side == 'front' else -1.0
        if kind == 'drop-off':
            # the ToF beams hit the floor 0.10-0.15 m ahead of / behind the axle. Marks stay outside
            # robot_radius (0.17 m): a mark inside the footprint puts the robot "in collision" and
            # Nav2 then refuses every motion, backing off included (it froze the robot)
            patch = [(sign * fx, fy) for fx in (0.20, 0.25, 0.30)
                     for fy in (-0.15, -0.10, -0.05, 0.0, 0.05, 0.10, 0.15)]
            self.hazards.append((x + math.cos(yaw) * sign * 0.2, y + math.sin(yaw) * sign * 0.2))
        else:
            # the object touches the bumper at that corner: mark it on that half, just outside
            # robot_radius (see above) rather than right at the bumper
            if '-' in where:
                lr = 1.0 if where.endswith('left') else -1.0
                patch = [(sign * fx, lr * fy) for fx in (0.20, 0.24) for fy in (-0.02, 0.03, 0.08, 0.13)]
            else:   # slip: whatever holds the robot, it is across the whole width
                patch = [(sign * fx, fy) for fx in (0.20, 0.24)
                         for fy in (-0.13, -0.08, -0.03, 0.03, 0.08, 0.13)]
        c, s = math.cos(yaw), math.sin(yaw)
        for fx, fy in patch:
            self.marks.append((x + c * fx - s * fy, y + s * fx + c * fy))
        self.hazard_pub.publish(self.cloud([(hx, hy, 0.1) for hx, hy in self.marks]))
        self.say(f'{kind} {where} at ({x:.2f}, {y:.2f}): marked, backing off', warn=True)

        if self.goal is not None:
            goal = self.goal
            self.cancel_goal()
            if kind == 'drop-off':
                self.blocked.append((goal['x'], goal['y']))
            elif not goal['home']:
                self.goal_failed(goal)       # a bumper hit: try once more (around the mark)
        if self.recovering or self.locks['pause'] or self.locks['e_stop']:
            return
        if self.now() - self.last_joy < self.p['manual_resume_delay']:
            return                           # you are driving: no automatic backing off
        distance = self.p['backoff_distance'] if kind == 'drop-off' else self.p['bump_backoff_distance']
        self.back_off(distance, forward=side == 'rear')

    def back_off(self, distance, forward=False):
        """BackUp (or DriveOnHeading when forward) by distance; exploring waits until it is done."""
        if forward:
            client, goal = self.drive, DriveOnHeading.Goal()
        else:
            client, goal = self.backup, BackUp.Goal()
        goal.target.x = distance
        goal.speed = self.p['backoff_speed']
        goal.time_allowance = Duration(seconds=15.0).to_msg()
        if not client.server_is_ready():
            self.say('backup behaviour not available: back off with the stick', warn=True)
            return
        self.recovering = True
        future = client.send_goal_async(goal)
        future.add_done_callback(self.on_recovery_accepted)

    def on_recovery_accepted(self, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.recovering = False
            return
        handle.get_result_async().add_done_callback(self.on_recovery_done)

    def on_recovery_done(self, _future):
        self.recovering = False

    # --- goals -----------------------------------------------------------------------------
    def send_goal(self, x, y, yaw, home=False):
        self.seq += 1
        pose = PoseStamped()
        pose.header.frame_id = self.p['map_frame']
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        self.goal_pub.publish(pose)
        self.goal = {'seq': self.seq, 'x': x, 'y': y, 'handle': None, 'start': self.now(), 'home': home}
        self.last_replan = self.now()
        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal.behavior_tree = self.p['behavior_tree']
        future = self.nav.send_goal_async(goal)
        seq = self.seq
        future.add_done_callback(lambda f: self.on_goal_accepted(seq, f))

    def on_goal_accepted(self, seq, future):
        handle = future.result()
        if self.goal is None or self.goal['seq'] != seq:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()   # superseded while it was being sent
            return
        if handle is None or not handle.accepted:
            # Nav2 not ready (e.g. still activating): not the goal's fault, try again shortly
            if self.goal is not None and self.goal['seq'] == seq:
                self.goal = None
            self.retry_at = self.now() + 2.0
            self.say('Nav2 rejected the goal, retrying', warn=True)
            return
        self.goal['handle'] = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(seq, f.result()))

    def on_result(self, seq, response):
        ok = response.status == GoalStatus.STATUS_SUCCEEDED
        code = response.result.error_code
        why = f'status {response.status}, error {code}'
        if not ok and code in BUSY_ERRORS:
            # the Pi lagged (stale TF or planner timeout): says nothing about the spot, so retry it
            # without counting it as a failure (counting it blacklisted good frontiers)
            if self.goal is not None and self.goal['seq'] == seq:
                self.goal = None
                self.retry_at = self.now() + 1.0
                self.say(f'Nav2 lagged ({why}), retrying', warn=True)
                return
        self.finish(seq, ok, why)

    def finish(self, seq, ok, why):
        if self.goal is None or self.goal['seq'] != seq:
            return   # a goal we cancelled ourselves
        goal, self.goal = self.goal, None
        if goal['home']:
            self.done = True
            self.say('back at the start: exploration finished (save the map: tools/save_map.sh NAME)')
            return
        xy = (goal['x'], goal['y'])
        if ok:
            # reached: block it, so a spot the lidar cannot see into is not tried for ever
            self.blocked.append(xy)
            self.tick()   # plan the next one now instead of on the next timer tick
            return
        again = self.goal_failed(goal)
        self.say(f"goal ({xy[0]:.2f}, {xy[1]:.2f}) failed ({why}), "
                 f"{'blocked' if again else 'will retry once'}")
        self.check_stuck(xy)

    def check_stuck(self, goal_xy):
        pose = self.robot_pose()
        if pose is None or not self.stuck.failure(self.now(), pose[0], pose[1], *goal_xy):
            return
        self.say(f"stuck at ({pose[0]:.2f}, {pose[1]:.2f}): backing up, avoiding that direction "
                 f"for {self.p['stuck_avoid_time']:.0f} s", warn=True)
        if self.clear_local.service_is_ready():
            # a stale obstacle in the local costmap may be what blocks the way
            self.clear_local.call_async(ClearEntireCostmap.Request())
        self.back_off(self.p['stuck_backoff_distance'])

    def goal_failed(self, goal):
        """One failure can be the Pi being too busy (planner timeouts) or a bump: the second blocks."""
        xy = (goal['x'], goal['y'])
        r = self.p['blocked_radius']
        again = any(math.hypot(xy[0] - fx, xy[1] - fy) < r for fx, fy in self.failed)
        (self.blocked if again else self.failed).append(xy)
        self.retry_at = self.now() + 2.0
        return again

    def cancel_goal(self):
        if self.goal is None:
            return
        if self.goal['handle'] is not None:
            self.goal['handle'].cancel_goal_async()
        self.goal = None   # on_goal_accepted cancels a goal that is still being sent

    # --- main loop -------------------------------------------------------------------------
    def check_nav_active(self):
        if self.nav_active_pending or not self.nav_active_client.service_is_ready():
            return
        self.nav_active_pending = True

        def done(future):
            self.nav_active_pending = False
            self.nav_active = future.result() is not None and future.result().success
        self.nav_active_client.call_async(Trigger.Request()).add_done_callback(done)

    def tick(self):
        if not self.nav_active:
            self.check_nav_active()
            return
        if self.grid is None or not self.nav.server_is_ready():
            return
        pose = self.robot_pose()
        if pose is None:
            return
        if self.home is None:
            self.home = pose
        self.stuck.moved(pose[0], pose[1])

        lock = 'e-stop' if self.locks['e_stop'] else 'paused (Menu resumes)' if self.locks['pause'] else ''
        manual = self.now() - self.last_joy < self.p['manual_resume_delay']
        if lock or manual:
            self.cancel_goal()
            self.say(lock or 'joystick in control, resuming when the stick is released', warn=bool(lock))
            return
        if self.recovering:
            self.slip.reset()           # backing off: judge afresh afterwards
        else:
            self.check_obstacles()
            self.check_slip()
        if self.recovering or self.done or self.now() < self.retry_at:
            return

        if self.goal is not None:
            if self.now() - self.goal['start'] > self.p['goal_timeout']:
                xy = (self.goal['x'], self.goal['y'])
                self.blocked.append(xy)
                self.cancel_goal()
                self.say('goal timed out, trying another')
                self.check_stuck(xy)
            elif not self.goal['home'] and self.now() - self.last_replan > self.p['replan_period']:
                self.last_replan = self.now()
                goals, mask = self.search(pose)
                if not frontier.near_frontier(self.grid, mask, self.goal['x'], self.goal['y'],
                                              self.p['clearance'] + 0.15):
                    # explored on the way there: send the next goal straight away, Nav2 switches
                    # to it without stopping (cancelling first would halt the robot)
                    self.goal = None
                    self.start_next(pose, goals)
            return

        self.start_next(pose, self.search(pose)[0])

    def start_next(self, pose, goals):
        if goals:
            g = goals[0]
            self.say(f'{len(goals)} frontiers, going to ({g.x:.2f}, {g.y:.2f}), '
                     f'{g.distance:.1f} m away, {g.size:.1f} m wide')
            self.send_goal(g.x, g.y, math.atan2(g.y - pose[1], g.x - pose[0]))
        elif self.p['return_home'] and math.hypot(pose[0] - self.home[0], pose[1] - self.home[1]) > 0.3:
            self.say('no frontiers left: returning to the start')
            self.send_goal(*self.home, home=True)
        else:
            self.done = True
            self.say('no frontiers left: exploration finished (save the map: tools/save_map.sh NAME)')

    def search(self, pose):
        goals, mask = frontier.find_goals(
            self.grid, pose[:2], clearance=self.p['clearance'], min_size=self.p['min_frontier_size'],
            size_weight=self.p['size_weight'], blocked=self.blocked, blocked_radius=self.p['blocked_radius'])
        goals = [g for g in goals if all(math.hypot(g.x - hx, g.y - hy) >= self.p['hazard_radius']
                                         for hx, hy in self.hazards)]
        # directions that recently got the robot stuck come last (not dropped: when nothing else
        # is left they are tried again rather than "finishing" with frontiers left)
        now = self.now()
        goals.sort(key=lambda g: self.stuck.avoids(now, g.x, g.y))
        rows, cols = np.nonzero(mask)
        self.frontier_pub.publish(self.cloud(
            [(*self.grid.point(r, c), 0.05) for r, c in zip(rows[::2], cols[::2])]))
        return goals, mask


def main(args=None):
    rclpy.init(args=args)
    node = Explorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
