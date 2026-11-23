#!/usr/bin/env python3
"""Four bumper microswitches -> std_msgs/Bool on /bungy/bumper/<position> (true = pressed).

The switches are wired NC to GND with the internal pull-up (config.txt gpio=...=ip,pu), so the
input reads 0 at rest and 1 when pressed or when a wire is broken: a wiring fault looks like a
bump. Inputs are polled and debounced; each state is published on change and at publish_rate so
consumers can detect a dead node.
"""
import rclpy
import rclpy.executors
from rclpy.node import Node
from std_msgs.msg import Bool

from bungy_bringup import hw_map


class BumperNode(Node):
    def __init__(self):
        super().__init__('bumper')
        self.declare_parameter('hw_map', '')
        self.declare_parameter('gpio_chip', 'gpiochip0')
        self.declare_parameter('poll_rate', 200.0)
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('debounce', 0.02)
        g = lambda n: self.get_parameter(n).value
        cfg = hw_map.load(g('hw_map'))

        import gpiod  # python3-libgpiod 1.6
        self.chip = gpiod.Chip(g('gpio_chip'))
        self.positions = list(hw_map.POSITIONS)
        gpios = [cfg['bumper_gpio'][p] for p in self.positions]
        self.lines = self.chip.get_lines(gpios)
        self.lines.request(consumer='bungy_bumper', type=gpiod.LINE_REQ_DIR_IN,
                           flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_UP)
        self.pubs = [self.create_publisher(Bool, f'/bungy/bumper/{hw_map.topic_name(p)}', 10)
                     for p in self.positions]

        self.debounce_ticks = max(1, round(g('debounce') * g('poll_rate')))
        self.state = [bool(v) for v in self.lines.get_values()]
        self.count = [0] * len(self.positions)
        for p, gp, s in zip(self.positions, gpios, self.state):
            self.get_logger().info(f'{p}: GPIO{gp}, {"PRESSED" if s else "released"}')

        self.create_timer(1.0 / g('poll_rate'), self.poll)
        self.create_timer(1.0 / g('publish_rate'), self.publish_all)

    def poll(self):
        for i, raw in enumerate(self.lines.get_values()):
            raw = bool(raw)
            if raw == self.state[i]:
                self.count[i] = 0
                continue
            self.count[i] += 1
            if self.count[i] >= self.debounce_ticks:
                self.state[i], self.count[i] = raw, 0
                if raw:
                    self.get_logger().warn(f'{self.positions[i]} PRESSED')
                else:
                    self.get_logger().info(f'{self.positions[i]} released')
                self.pubs[i].publish(Bool(data=raw))

    def publish_all(self):
        for pub, s in zip(self.pubs, self.state):
            pub.publish(Bool(data=s))

    def destroy_node(self):
        self.lines.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BumperNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
