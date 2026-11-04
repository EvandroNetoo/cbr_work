"""Last base command gate on Banana: no external session or Wi-Fi dependency."""

import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Freshness:
    """Check reception silence AND source age; queued data cannot revive motion."""

    def __init__(self):
        self.samples = {}

    def update(self, name, stamp_sec, received_sec):
        self.samples[name] = (stamp_sec, received_sec)

    def ready(self, ros_sec, steady_sec):
        limits = {'command': 0.35, 'scan': 0.8, 'odom': 0.35}
        return all(
            name in self.samples
            and 0 <= steady_sec - self.samples[name][1] <= limit
            and -0.1 <= ros_sec - self.samples[name][0] <= limit
            for name, limit in limits.items())


class BaseNetworkGuard(Node):
    def __init__(self, *, context=None):
        super().__init__('base_network_guard', context=context)
        self.freshness = Freshness()
        self.command = None
        self.output = self.create_publisher(TwistStamped, '/cmd_vel_guarded', 1)
        self.create_subscription(TwistStamped, '/cmd_vel', self._command, 1)
        self.create_subscription(LaserScan, '/scan_front',
                                 lambda msg: self._sample('scan', msg),
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/wheel/odom',
                                 lambda msg: self._sample('odom', msg),
                                 qos_profile_sensor_data)
        self.create_timer(0.05, self._tick)

    def _sample(self, name, msg):
        stamp = msg.header.stamp
        self.freshness.update(name, stamp.sec + stamp.nanosec * 1e-9,
                              time.monotonic())

    def _command(self, msg):
        twist = msg.twist
        if not all(math.isfinite(value) for vector in (twist.linear, twist.angular)
                   for value in (vector.x, vector.y, vector.z)):
            self.command = None
            return
        self.command = msg
        self._sample('command', msg)

    def _tick(self):
        now = self.get_clock().now()
        if (self.command is not None and self.freshness.ready(
                now.nanoseconds * 1e-9, time.monotonic())):
            self.output.publish(self.command)
        else:
            stop = TwistStamped()
            stop.header.stamp = now.to_msg()
            self.output.publish(stop)


def main(args=None):
    rclpy.init(args=args)
    node = BaseNetworkGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
