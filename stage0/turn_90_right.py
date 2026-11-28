"""Operator-started bounded ROS command for the isolated ground candidate."""
import argparse
import json
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from sensor_msgs.msg import Imu
from turn_angle_tracker import TurnTracker


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--run', action='store_true')
    if not p.parse_args().run:
        p.print_help()
        return
    rclpy.init()
    n = Node('stage1_bounded_ground_command')
    pub = n.create_publisher(Twist, '/cmd_vel_imu_commissioning', 1)
    status = {'value': None, 'time': 0.0}
    def on_status(msg):
        status.update(value=json.loads(msg.data), time=time.monotonic())
    n.create_subscription(String, '/stage0/status', on_status, 10)
    tracker = TurnTracker()
    imu = {'last': 0., 'error': None, 'armed': False}
    def on_imu(msg):
        if not imu['armed']:
            return
        try:
            tracker.add(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.angular_velocity.z)
            imu['last'] = time.monotonic()
        except ValueError as exc:
            imu['error'] = str(exc)
    n.create_subscription(Imu, '/imu/data', on_imu, 100)
    client = n.create_client(SetParameters, '/stage0_duplex_base_bridge/set_parameters')
    def spin_until(predicate, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=.02)
            if predicate():
                return True
        return False
    def state():
        return status['value'] or {}
    def fresh():
        return time.monotonic() - status['time'] < 1.5
    def enable(value):
        req = SetParameters.Request()
        req.parameters = [Parameter('enable_motion', Parameter.Type.BOOL, value).to_parameter_msg()]
        future = client.call_async(req)
        if not spin_until(future.done, 2):
            raise RuntimeError('parameter service timeout')
        result = future.result().results[0]
        if not result.successful:
            raise RuntimeError(result.reason)
    try:
        if not spin_until(lambda: fresh() and state().get('state') == 'READY' and client.service_is_ready(), 15):
            raise RuntimeError('bridge not ready')
        enable(True)
        start = time.monotonic()
        while time.monotonic() - start < 3:
            pub.publish(Twist())
            rclpy.spin_once(n, timeout_sec=.02)
            if fresh() and state().get('command_gate', {}).get('state') == 'IDLE':
                break
        else:
            raise RuntimeError('zero handshake failed')
        imu['armed'] = True
        if not spin_until(lambda: imu['last'] > 0 or imu['error'], 1):
            raise RuntimeError('IMU not available')
        end = time.monotonic() + 12.0
        while time.monotonic() < end:
            if imu['error'] or time.monotonic() - imu['last'] > .2:
                raise RuntimeError('IMU fault or stale: ' + str(imu['error']))
            if tracker.reached:
                break
            if tracker.angle > .2:
                raise RuntimeError('unexpected turn direction')
            gate = state().get('command_gate', {})
            if not fresh() or state().get('state') != 'READY' or gate.get('state') == 'FAULT':
                raise RuntimeError('bridge fault or stale status')
            msg = Twist()
            msg.angular.z = -.2
            pub.publish(msg)
            rclpy.spin_once(n, timeout_sec=.02)
        if not tracker.reached:
            raise RuntimeError('turn timeout before target')
        print('target reached, radians:', tracker.angle, flush=True)
    finally:
        until = time.monotonic() + .5
        while time.monotonic() < until:
            pub.publish(Twist())
            rclpy.spin_once(n, timeout_sec=.02)
        if client.service_is_ready():
            try:
                enable(False)
            except Exception as exc:
                print('disable failed:', exc, flush=True)
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
