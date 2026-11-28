#!/usr/bin/env python3
"""Publish map->base_link as /amcl_pose for the console while SLAM owns the map."""
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class MapPoseRelay(Node):
    def __init__(self):
        super().__init__('console_map_pose_relay')
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.warned = False
        self.timer = self.create_timer(.2, self.tick)

    def tick(self):
        try:
            tf = self.buffer.lookup_transform('map', 'base_link', Time())
        except Exception:
            if not self.warned:
                self.get_logger().warn('map->base_link not available yet')
                self.warned = True
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = tf.header.stamp
        msg.pose.pose.position.x = t.x
        msg.pose.pose.position.y = t.y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = .25 ** 2
        msg.pose.covariance[35] = math.radians(15) ** 2
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MapPoseRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
