#!/usr/bin/env python3
"""Last stage before the drive: blocks linear motion towards a bumper hit, a drop-off or a low obstacle.

  /cmd_vel (twist_mux output) -> safety_filter -> /cmd_vel_safe -> twist_to_stamped_relay

It sits after twist_mux, so it applies to every source including the joystick. A blocked side only
removes the linear velocity towards that side: driving away and turning stay possible.

Drop-offs additionally latch: from the first detection the robot may not turn, and the side stays
blocked, until it has backed off cliff_backoff (odometry) from the last place the drop-off was
seen. Bumper hits latch the same way (turning stays allowed): the side stays blocked until the
robot has backed off bumper_backoff, so it does not push into the same object again as soon as the
switch springs back. When a front sensor fires, the edge is only ~8 cm ahead of the axle and the wheels are 9.2 cm
from the centre, so turning in place there would swing a wheel over the edge.

Per position (front-left, front-right, rear-left, rear-right) the side is blocked when
  - its bumper is pressed (and for bumper_hold seconds after release; a broken wire reads pressed)
  - its ToF sees no floor: range > floor + cliff_margin or +inf (cliff_count readings in a row)
  - its ToF sees something above the floor: range < floor - obstacle_margin or -inf (same count)
  - its bumper or ToF topic is silent for sensor_timeout (node dead or sensor failed)
floor = expected flat-floor range per sensor from hw_map.yaml (tof_floor_mm - tof_offset_mm).
The state is published on /bungy/safety_state (std_msgs/String) on every change.
"""
import math

import rclpy
import rclpy.executors
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, String

from bungy_bringup import hw_map


class Side:
    def __init__(self, floor):
        self.floor = floor
        self.bumper = False
        self.bumper_release = -1e9
        self.bumper_rx = -1e9
        self.tof_rx = -1e9
        self.tof_bad = 0
        self.tof_kind = ''


class SafetyFilter(Node):
    def __init__(self):
        super().__init__('safety_filter')
        self.declare_parameter('hw_map', '')
        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/cmd_vel_safe')
        self.declare_parameter('use_bumpers', True)
        self.declare_parameter('use_tof', True)
        self.declare_parameter('tof_obstacles', True)   # false: only drop-offs, e.g. to cross door sills
        self.declare_parameter('cliff_margin', 0.030)     # m of range; 30 mm range = 26 mm drop
        self.declare_parameter('obstacle_margin', 0.020)  # m of range; 20 mm range = 17 mm height
        self.declare_parameter('cliff_count', 2)
        self.declare_parameter('bumper_hold', 0.5)
        self.declare_parameter('sensor_timeout', 0.5)
        self.declare_parameter('cliff_backoff', 0.08)     # m to back off after a drop-off before turning
        self.declare_parameter('bumper_backoff', 0.05)    # m to back off after a bumper hit
        self.declare_parameter('odom_topic', '/bungy/odometry/filtered')
        g = lambda n: self.get_parameter(n).value
        self.p = {n: g(n) for n in ('use_bumpers', 'use_tof', 'tof_obstacles', 'cliff_margin',
                                    'obstacle_margin', 'cliff_count', 'bumper_hold', 'sensor_timeout',
                                    'cliff_backoff', 'bumper_backoff')}
        cfg = hw_map.load(g('hw_map'))
        floor_mm, off_mm = cfg.get('tof_floor_mm', {}), cfg.get('tof_offset_mm', {})

        self.sides = {}
        for pos in hw_map.POSITIONS:
            floor = (floor_mm.get(pos, 47.1 + off_mm.get(pos, 0.0)) - off_mm.get(pos, 0.0)) / 1000.0
            self.sides[pos] = Side(floor)
            name = hw_map.topic_name(pos)
            self.create_subscription(Bool, f'/bungy/bumper/{name}',
                                     lambda m, p=pos: self.on_bumper(p, m), 10)
            self.create_subscription(Range, f'/bungy/tof/{name}',
                                     lambda m, p=pos: self.on_tof(p, m), 10)

        self.pose = None      # (x, y) from odometry
        self.odom_rx = -1e9
        self.latch = {'front': None, 'rear': None}  # last (x, y) where a drop-off was seen
        self.bump_latch = {'front': None, 'rear': None}  # last (x, y) where a bumper was pressed
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 10)
        self.pub = self.create_publisher(Twist, g('output_topic'), 10)
        self.state_pub = self.create_publisher(String, '/bungy/safety_state', 10)
        self.create_subscription(Twist, g('input_topic'), self.on_cmd, 10)
        self.last_cmd = None
        self.last_state = None
        self.create_timer(0.05, self.update)
        self.get_logger().info(
            f'{g("input_topic")} -> {g("output_topic")}, floor '
            + ', '.join(f'{p} {s.floor * 1000:.1f} mm' for p, s in self.sides.items()))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- inputs ----------------------------------------------------------------------------
    def on_bumper(self, pos, msg):
        s = self.sides[pos]
        s.bumper_rx = self.now()
        if s.bumper and not msg.data:
            s.bumper_release = s.bumper_rx
        s.bumper = msg.data
        if msg.data:
            self.update()  # react at once, not on the next timer tick

    def on_tof(self, pos, msg):
        s = self.sides[pos]
        s.tof_rx = self.now()
        r = msg.range
        kind = ''
        if math.isinf(r) and r > 0 or r > s.floor + self.p['cliff_margin']:
            kind = 'drop-off'
        elif self.p['tof_obstacles'] and (math.isinf(r) or r < s.floor - self.p['obstacle_margin']):
            kind = 'obstacle'
        if kind:
            s.tof_bad += 1
            s.tof_kind = kind
        else:
            s.tof_bad = 0
        if s.tof_bad == self.p['cliff_count']:
            self.update()

    # --- decision --------------------------------------------------------------------------
    def reasons(self, pos):
        s, t, p = self.sides[pos], self.now(), self.p
        out = []
        if p['use_bumpers']:
            if t - s.bumper_rx > p['sensor_timeout']:
                out.append('bumper silent')
            elif s.bumper:
                out.append('bumper')
            elif t - s.bumper_release < p['bumper_hold']:
                out.append('bumper (hold)')
        if p['use_tof']:
            if t - s.tof_rx > p['sensor_timeout']:
                out.append('tof silent')
            elif s.tof_bad >= p['cliff_count']:
                out.append(s.tof_kind)
        return out

    def on_odom(self, msg):
        self.odom_rx = self.now()
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def evaluate(self):
        """Returns (front blocked, rear blocked, turning blocked, reasons per position)."""
        r = {pos: self.reasons(pos) for pos in self.sides}
        odom_ok = self.pose is not None and self.now() - self.odom_rx < self.p['sensor_timeout']
        for side in ('front', 'rear'):
            sensors = [r[f'{side}-{lr}'] for lr in ('left', 'right')]
            self.update_latch(self.latch, side, any('drop-off' in v for v in sensors),
                              self.p['cliff_backoff'], odom_ok)
            pressed = any(x in ('bumper', 'bumper (hold)') for v in sensors for x in v)  # not 'silent'
            self.update_latch(self.bump_latch, side, pressed,
                              self.p['bumper_backoff'], odom_ok)
        front = (any(r[p] for p in ('front-left', 'front-right')) or self.latch['front'] is not None
                 or self.bump_latch['front'] is not None)
        rear = (any(r[p] for p in ('rear-left', 'rear-right')) or self.latch['rear'] is not None
                or self.bump_latch['rear'] is not None)
        no_turn = self.latch['front'] is not None or self.latch['rear'] is not None
        return front, rear, no_turn, r

    def update_latch(self, latch, side, active, backoff, odom_ok):
        """Latch at the last place `active` was seen; release after backing off `backoff` from it."""
        if active:
            latch[side] = self.pose if odom_ok else (latch[side] or (math.nan, math.nan))
        elif latch[side] is not None and odom_ok:
            lx, ly = latch[side]
            if math.isnan(lx):  # latched before odometry was available: start counting now
                latch[side] = self.pose
            elif math.hypot(self.pose[0] - lx, self.pose[1] - ly) >= backoff:
                latch[side] = None

    def filter(self, cmd):
        front, rear, no_turn, _ = self.evaluate()
        out = Twist()
        out.linear.x = cmd.linear.x
        out.angular.z = 0.0 if no_turn else cmd.angular.z
        if front and out.linear.x > 0.0:
            out.linear.x = 0.0
        if rear and out.linear.x < 0.0:
            out.linear.x = 0.0
        return out

    def on_cmd(self, msg):
        self.last_cmd = (msg, self.now())
        self.pub.publish(self.filter(msg))

    def update(self):
        _, _, no_turn, r = self.evaluate()
        parts = [f'{p}: {"+".join(v)}' for p, v in r.items() if v]
        parts += [f'{side} drop-off latched (back off {self.p["cliff_backoff"] * 100:.0f} cm, '
                  'no turning)' for side, v in self.latch.items() if v is not None
                  and not any('drop-off' in r[f'{side}-{lr}'] for lr in ('left', 'right'))]
        parts += [f'{side} bumper latched (back off {self.p["bumper_backoff"] * 100:.0f} cm)'
                  for side, v in self.bump_latch.items() if v is not None
                  and not any(x in ('bumper', 'bumper (hold)')
                              for lr in ('left', 'right') for x in r[f'{side}-{lr}'])]
        text = ', '.join(parts) or 'clear'
        if text != self.last_state:
            self.last_state = text
            if text == 'clear':
                self.get_logger().info('safety: clear')
            else:
                self.get_logger().warning(f'safety: {text}')
            self.state_pub.publish(String(data=text))
            # re-send the last command with the new limits instead of waiting for the next one
            if self.last_cmd and self.now() - self.last_cmd[1] < 0.15:
                self.pub.publish(self.filter(self.last_cmd[0]))


def main(args=None):
    rclpy.init(args=args)
    node = SafetyFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
