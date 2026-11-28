#!/usr/bin/env python3
"""Republish the latched /map at 1 Hz on /map_live for the web console.

rosbridge subscriptions are volatile; a transient-local map published once by
map_server would never reach a late browser. This relay keeps a 1 Hz stream.
"""
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class MapVisRelay(Node):
    def __init__(self):
        super().__init__('console_map_vis_relay')
        qos = QoSProfile(depth=1,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.latest = None
        self.pub = self.create_publisher(OccupancyGrid, '/map_live', 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.create_timer(1.0, self.tick)

    def on_map(self, msg):
        self.latest = msg

    def tick(self):
        if self.latest is not None:
            self.pub.publish(self.latest)


def main():
    rclpy.init()
    node = MapVisRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
