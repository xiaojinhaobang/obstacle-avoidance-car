"""Check the Stage 3 action over DDS using a stationary, actuator-free fixture."""

import argparse
import json
from pathlib import Path
from threading import Thread
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateThroughPoses
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from navigation_task import ACTION_NAME, CornerAction, call, route_goal


def verify(out, reference, mode):
    out.mkdir()
    calls = []

    def backend(interrupted, feedback):
        calls.append('first_leg')
        feedback((*reference['route_xy'][0], 0.), 3)
        time.sleep(.12)
        calls.append('turn')
        feedback((*reference['corner_xy'], -0.5), 2)
        if mode in ('cancel', 'cancel_unconfirmed'):
            deadline = time.monotonic() + 7.
            while not interrupted() and time.monotonic() < deadline:
                time.sleep(.01)
            if not interrupted():
                raise RuntimeError('fixture did not receive cancellation')
            calls.append('stop')
            return {'passed': False, 'motion_isolated': mode == 'cancel'}
        time.sleep(.12)
        calls.append('second_leg')
        end_pose = (*reference['goal_xy'], -1.57)
        feedback(end_pose, 1)
        time.sleep(.12)
        calls.append('stop')
        return {'passed': True, 'motion_isolated': True, 'second_leg': {'final_map_xy_yaw': end_pose}}

    active_reference = dict(reference, passed=mode != 'preflight_reject')
    server = CornerAction(out, active_reference, backend, name=f'stage3_task_{mode}')
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(server)
    thread = Thread(target=executor.spin)
    thread.start()
    node = Node(f'stage3_task_client_{mode}')
    client = ActionClient(node, NavigateThroughPoses, ACTION_NAME)
    phases = []

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=8.)
        if not future.done():
            raise RuntimeError('fixture action request timed out')
        return future.result()

    try:
        if not client.wait_for_server(timeout_sec=6.):
            raise RuntimeError('fixture action server did not appear')
        if mode == 'preflight_reject':
            assert not wait(client.send_goal_async(route_goal(reference))).accepted
            assert calls == []
            return {'accepted': False, 'backend_called': False}
        if mode == 'success':
            invalid = route_goal(reference)
            invalid.poses[-1].pose.position.x += .10
            assert not wait(client.send_goal_async(invalid)).accepted
            assert call(out, reference) == 0
            response = json.loads((out / 'task_client.json').read_text())
            report = json.loads((out / 'report.json').read_text())
            assert response['phases'] == [3, 2, 1, 0] and response['status'] == GoalStatus.STATUS_SUCCEEDED
            assert response['goal_uuid'] == report['task_goal_uuid']
            assert calls == ['first_leg', 'turn', 'second_leg', 'stop']
            return dict(response, changed_goal_rejected=True, execution_order=calls,
                        motion_isolated=report['motion_isolated'])

        def feedback(message):
            phases.append(message.feedback.number_of_poses_remaining)

        handle = wait(client.send_goal_async(route_goal(reference), feedback_callback=feedback))
        assert handle.accepted
        deadline = time.monotonic() + 6.
        while 2 not in phases and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.04)
        assert 2 in phases
        assert not wait(client.send_goal_async(route_goal(reference))).accepted
        cancel = wait(handle.cancel_goal_async())
        assert len(cancel.goals_canceling) == 1
        result = wait(handle.get_result_async())
        assert result.status == (GoalStatus.STATUS_CANCELED if mode == 'cancel' else GoalStatus.STATUS_ABORTED)
        assert phases == [3, 2] and calls == ['first_leg', 'turn', 'stop']
        report = json.loads((out / 'report.json').read_text())
        assert report['task_cancel_requested'] and report['task_status'] == result.status
        return {'status': result.status, 'phases': phases, 'execution_order': calls,
                'concurrent_goal_rejected': True, 'motion_isolated': report['motion_isolated']}
    finally:
        if calls and not server.done.is_set():
            server.shutdown_requested.set()
        executor.shutdown(timeout_sec=10.)
        thread.join(10.)
        server.server.destroy()
        server.destroy_node()
        node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    reference = json.loads(args.reference.read_text())
    assert reference['passed']
    rclpy.init()
    try:
        report = {'passed': True, 'scope': 'real ROS 2 action traffic, stationary fixture with no actuator connection'}
        for mode in ('success', 'cancel', 'cancel_unconfirmed', 'preflight_reject'):
            report[mode] = verify(args.output / mode, reference, mode)
        (args.output / 'task_check.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report), flush=True)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
