"""Run the board's PWM bridge with cooperative shutdown and atomic reports."""

import argparse
import math
from pathlib import Path
import signal
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bridge-dir', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=20)
    parser.add_argument('--clock-timeout', type=float, default=30)
    parser.add_argument('--report', type=Path, required=True)
    parser.add_argument('--encoder-clock', action='store_true')
    args, ros_args = parser.parse_known_args()
    if not (math.isfinite(args.seconds) and 5 <= args.seconds <= 240
            and 3 <= args.clock_timeout <= 90):
        parser.error('bounded 5..240s capture and 3..90s clock wait required')
    sys.path.insert(0, str(args.bridge_dir.resolve()))
    from duplex_base_bridge import DuplexBridge
    from robot_clock import wait_ready

    stop_requested = False

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    wait_ready(args.clock_timeout)
    if stop_requested:
        return 130
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    pending = args.report.with_name(f'.{args.report.name}.partial')
    try:
        if args.encoder_clock:
            from encoder_clock import EncoderClock
            node = DuplexBridge(str(pending), clock_factory=EncoderClock)
        else:
            node = DuplexBridge(str(pending))
        until = time.monotonic() + args.seconds
        while not stop_requested and time.monotonic() < until and not node.core.fault:
            rclpy.spin_once(node, timeout_sec=.01)
        if not node.core.ready and not node.core.fault:
            node.core.fault = 'NOT_READY_AT_CAPTURE_END'
        return 2 if node.core.fault else 0
    finally:
        try:
            if node is not None:
                try:
                    node.close()
                    pending.replace(args.report)
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
