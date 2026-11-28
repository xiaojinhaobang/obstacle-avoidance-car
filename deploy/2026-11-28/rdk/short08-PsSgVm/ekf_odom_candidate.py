"""Isolated provisional covariance adapter for stage 1; no actuation."""
import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry


class Adapter(Node):
    def __init__(self):
        super().__init__('stage1_odom_covariance_candidate')
        self.output = self.create_publisher(Odometry, '/stage1/odom_candidate', 10)
        self.create_subscription(Odometry, '/odom', self.receive, 10)

    def receive(self, msg):
        if not math.isfinite(msg.twist.twist.linear.x):
            return
        # Provisional 0.02 m/s standard deviation, not a measurement.
        msg.twist.covariance[0] = 0.0004
        self.output.publish(msg)


def main():
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
