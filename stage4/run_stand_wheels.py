"""One operator-supervised, fixed-stand wheel capture over the guarded bridge."""

import argparse
import json
import math
from pathlib import Path
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report', type=Path, required=True)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--stand-confirmed', action='store_true')
    mode.add_argument('--ground-confirmed', action='store_true')
    args = parser.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('stage4_stand_wheel_trial')
    topic = '/cmd_vel_imu_commissioning'
    pub = node.create_publisher(Twist, topic, 1)
    client = node.create_client(SetParameters, '/stage0_duplex_base_bridge/set_parameters')
    status, status_at, wheel_at, zero = {}, 0., 0., 0
    interrupted = False
    scan_at = imu_at = 0.
    scan_clear = False
    wheel_pose = None
    gyro_angle = 0.
    last_imu_ns = None
    report = {'passed': False, 'motion_requested': False}

    def interrupt(_sig, _frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)

    def on_status(msg):
        nonlocal status, status_at
        status, status_at = json.loads(msg.data), time.monotonic()

    def on_wheel(msg):
        nonlocal wheel_at, zero, wheel_pose
        wheel_at = time.monotonic()
        p = msg.pose.pose.position
        wheel_pose = (p.x, p.y)
        twist = msg.twist.twist
        zero = zero + 1 if twist.linear.x == twist.angular.z == 0. else 0

    node.create_subscription(String, '/stage0/status', on_status, 10)
    node.create_subscription(Odometry, '/odom', on_wheel, 10)

    if args.ground_confirmed:
        def on_scan(msg):
            nonlocal scan_at, scan_clear
            scan_at = time.monotonic()
            scan_clear = False
            if (msg.header.frame_id != 'laser_link' or not 0 < msg.range_min < .28 < msg.range_max
                    or abs(msg.angle_increment) * len(msg.ranges) < 6.0):
                return
            valid = 0
            for i, distance in enumerate(msg.ranges):
                if not math.isfinite(distance) or not msg.range_min <= distance < msg.range_max:
                    continue
                valid += 1
                angle = msg.angle_min + i * msg.angle_increment
                if math.hypot(.035 + distance * math.cos(angle),
                              distance * math.sin(angle)) < .28:
                    return
            scan_clear = valid >= 30

        def on_imu(msg):
            nonlocal imu_at, gyro_angle, last_imu_ns
            rate = msg.angular_velocity.z
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            dt = 0. if last_imu_ns is None else (stamp - last_imu_ns) * 1e-9
            if not (math.isfinite(rate) and 0. <= dt <= .20):
                imu_at = 0.
                return
            gyro_angle += rate * dt
            imu_at, last_imu_ns = time.monotonic(), stamp

        node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
        node.create_subscription(Imu, '/imu/data', on_imu, 10)

    def wait(predicate, seconds, *, stopping=False):
        end = time.monotonic() + seconds
        while time.monotonic() < end and (stopping or not interrupted):
            if predicate():
                return True
            rclpy.spin_once(node, timeout_sec=.02)
        return False

    def gate():
        return status.get('command_gate', {})

    def healthy():
        now = time.monotonic()
        return (status.get('state') == 'READY' and not status.get('fault')
                # The bridge reports once per second and immediately on gate changes.
                and not gate().get('fault') and now - status_at < 1.25
                and now - wheel_at < .20 and node.count_publishers(topic) == 1
                and node.count_subscribers(topic) == 1)

    def ground_clear():
        now = time.monotonic()
        return not args.ground_confirmed or (
            scan_clear and now - scan_at < .25 and now - imu_at < .20
            and wheel_pose is not None and all(map(math.isfinite, wheel_pose)))

    def enable(value):
        request = SetParameters.Request()
        request.parameters = [Parameter('enable_motion', value=value).to_parameter_msg()]
        future = client.call_async(request)
        if not wait(future.done, 2., stopping=not value):
            raise RuntimeError('Bridge enable service timed out')
        result = future.result().results[0]
        if not result.successful:
            raise RuntimeError(result.reason)

    def zeros_until(predicate):
        pub.publish(Twist())
        return predicate()

    arm_requested = False
    try:
        if not wait(lambda: healthy() and ground_clear() and client.service_is_ready() and zero >= 8
                    and gate().get('state') == 'DISABLED' and not gate().get('enabled'), 12.):
            raise RuntimeError('Disabled bridge, unique command connection or standstill unavailable')
        arm_requested = True
        enable(True)  # The PWM bridge requires fresh paired telemetry before accepting this.
        if not wait(lambda: zeros_until(lambda: healthy() and gate().get('state') == 'IDLE'
                                        and (gate().get('mcu') or {}).get('state') == 1), 2.):
            raise RuntimeError('Zero handshake failed')
        command = Twist()
        command.linear.x = .05
        started = time.monotonic()
        start_xy, start_yaw = wheel_pose, gyro_angle
        report['started_mono_s'] = started
        while time.monotonic() - started < 2.5:
            if interrupted or not healthy() or (gate().get('mcu') or {}).get('state') != 1:
                raise RuntimeError('Interrupted or bridge readiness lost')
            if not ground_clear():
                raise RuntimeError('Ground clearance or sensor freshness lost')
            if args.ground_confirmed:
                if abs(gyro_angle - start_yaw) > .20:
                    raise RuntimeError('Ground heading limit reached')
                if math.dist(wheel_pose, start_xy) >= .16:
                    report['ended_by'] = 'travel_limit'
                    break
            report['motion_requested'] = True
            pub.publish(command)
            rclpy.spin_once(node, timeout_sec=.02)
        report['passed'] = True
    except Exception as error:
        report['fault'] = str(error)
    finally:
        try:
            if arm_requested:
                wait(lambda: zeros_until(lambda: False), .40, stopping=True)
                enable(False)
                disabled_at = time.monotonic()
                if not wait(lambda: status_at >= disabled_at and wheel_at >= disabled_at
                            and gate().get('state') == 'DISABLED' and not gate().get('enabled')
                            and (gate().get('mcu') or {}).get('state') == 2
                            and zero >= 8, 2.5, stopping=True):
                    raise RuntimeError('Disabled bridge, expired permit and zero wheels not confirmed')
                report['stop_confirmed'] = True
        except Exception as error:
            report.update(passed=False, stop_fault=str(error))
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            args.report.write_text(json.dumps(report, indent=2) + '\n')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
