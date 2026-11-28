#!/usr/bin/env python3
"""Long-running read-only duplex bridge for the navigation console.

Motion stays disabled. The bridge owns the serial port, publishes /odom and
/imu/*, and writes a report on exit. The lidar is provided by the separate
ros-lidar-observer.service; this process does not start it.
"""
import argparse
import signal
import sys
from pathlib import Path

import rclpy
from rclpy.signals import SignalHandlerOptions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bridge-dir', type=Path, required=True)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--clock-timeout', type=float, default=30.)
    args, ros_args = parser.parse_known_args()
    args.report.parent.mkdir(parents=True, exist_ok=True)

    sys.path.insert(0, str(args.bridge_dir.resolve()))
    from duplex_base_bridge import DuplexBridge
    from encoder_clock import EncoderClock
    from robot_clock import wait_ready

    wait_ready(args.clock_timeout)
    stop = False

    def request_stop(_signum, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = DuplexBridge(str(args.report), clock_factory=EncoderClock)
        while rclpy.ok() and not stop and not node.core.fault:
            rclpy.spin_once(node, timeout_sec=.05)
        if node.core.fault:
            print('bridge fault: ' + str(node.core.fault), flush=True)
    finally:
        if node is not None:
            try:
                node.close()
            finally:
                node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
