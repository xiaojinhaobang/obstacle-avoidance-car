#!/usr/bin/env python3
"""Console freeze trigger: disable motion, save the SLAM map, switch to AMCL.

Subscribes /freeze_map (std_msgs/Empty) and runs freeze_map.py once at a time.
The freeze is irreversible in-place; restart the stack to map again.
"""
import os
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Empty


class FreezeService(Node):
    def __init__(self):
        super().__init__('freeze_map_service')
        self.busy = False
        self.enable_pub = self.create_publisher(Bool, '/nav/enable', 10)
        self.create_subscription(Empty, '/freeze_map', self.on_freeze, 10)
        self.get_logger().info('freeze service ready: publish std_msgs/Empty to /freeze_map')

    def on_freeze(self, _msg):
        if self.busy:
            self.get_logger().warn('freeze already running')
            return
        self.busy = True
        threading.Thread(target=self.run_freeze, daemon=True).start()

    def run_freeze(self):
        try:
            self.enable_pub.publish(Bool(data=False))
            self.get_logger().info('freeze: motion disabled, saving map and switching to AMCL')
            time.sleep(1.0)
            env = os.environ.copy()
            env.setdefault('ROS_DOMAIN_ID', '221')
            env.setdefault('ROS_LOCALHOST_ONLY', '1')
            env.setdefault('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4')
            res = subprocess.run(
                ['python3', '/home/sunrise/console_stack/freeze_map.py'],
                capture_output=True, text=True, timeout=90, env=env)
            out = (res.stdout or '').strip()
            err = (res.stderr or '').strip()
            if res.returncode == 0:
                self.get_logger().info('freeze OK: ' + out[-300:])
            else:
                self.get_logger().error(
                    'freeze FAILED rc=%d out=%s err=%s' %
                    (res.returncode, out[-300:], err[-300:]))
        except Exception as exc:
            self.get_logger().error('freeze exception: %s' % exc)
        finally:
            self.busy = False


def main():
    rclpy.init()
    node = FreezeService()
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
