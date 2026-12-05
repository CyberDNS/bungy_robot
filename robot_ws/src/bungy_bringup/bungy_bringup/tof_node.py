#!/usr/bin/env python3
"""Four VL53L4CD ToF sensors behind the TCA9548A mux -> sensor_msgs/Range on /bungy/tof/<position>.

The sensors look down at the floor (60 deg below horizontal), so on flat floor each one reads about
47 mm (see config/hw_map.yaml). Published range follows REP 117:
  finite  measured distance minus the per-sensor offset from hw_map.yaml
  +inf    no target (nothing within range: a drop-off for a downward-looking sensor)
  -inf    target closer than the sensor can measure
A sensor that fails to read publishes nothing, so consumers see it as stale.
"""
import math
import threading

import rclpy
import rclpy.executors
from rclpy.node import Node
from sensor_msgs.msg import Range

from bungy_bringup import hw_map
from bungy_bringup.vl53l4cd import VL53L4CD, Mux

VALID = {0, 1, 2, 6}   # valid, sigma warnings, no-wrap-check warning
TOO_CLOSE = {3}


class TofNode(Node):
    def __init__(self):
        super().__init__('tof')
        self.declare_parameter('i2c_bus', 6)
        self.declare_parameter('hw_map', '')
        self.declare_parameter('timing_budget_ms', 50)
        self.declare_parameter('frame_prefix', 'bungy/')
        g = lambda n: self.get_parameter(n).value
        cfg = hw_map.load(g('hw_map'))
        offsets = cfg.get('tof_offset_mm', {})
        mux = Mux(g('i2c_bus'))

        self.sensors = []  # (sensor, offset_m, publisher, message template)
        for pos in hw_map.POSITIONS:
            ch = cfg['tof_mux_channel'][pos]
            name = hw_map.topic_name(pos)
            try:
                s = VL53L4CD(mux.bus_for(ch), timing_budget_ms=g('timing_budget_ms'))
                if not mux.kernel:
                    s.select = (lambda c=ch: mux.bus_for(c))
                s.init()
                s.start()
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'{pos} (mux channel {ch}): init failed: {e}')
                continue
            msg = Range()
            msg.header.frame_id = f"{g('frame_prefix')}tof_{name}_link"
            msg.radiation_type = Range.INFRARED
            msg.field_of_view = math.radians(18.0)
            msg.min_range = 0.0
            msg.max_range = 1.3
            pub = self.create_publisher(Range, f'/bungy/tof/{name}', 10)
            self.sensors.append((s, offsets.get(pos, 0.0) / 1000.0, pub, msg, pos))
            self.get_logger().info(f'{pos}: mux channel {ch}, offset {offsets.get(pos, 0.0)} mm')

        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def loop(self):
        errors = {}
        while self.running and rclpy.ok():
            for s, offset, pub, msg, pos in self.sensors:
                try:
                    d, status = s.read(timeout=0.3)
                except Exception as e:  # noqa: BLE001
                    errors[pos] = errors.get(pos, 0) + 1
                    if errors[pos] in (1, 100) or errors[pos] % 1000 == 0:
                        self.get_logger().warning(f'{pos}: read failed ({errors[pos]}x): {e}')
                    continue
                errors[pos] = 0
                if status in VALID:
                    msg.range = max(0.0, d / 1000.0 - offset)
                elif status in TOO_CLOSE:
                    msg.range = -math.inf
                else:
                    msg.range = math.inf
                msg.header.stamp = self.get_clock().now().to_msg()
                pub.publish(msg)

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=1.0)
        for s, *_ in self.sensors:
            try:
                s.stop()
            except OSError:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TofNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
