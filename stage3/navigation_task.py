"""Expose the verified stop-and-turn route as one ROS 2 NavigateThroughPoses goal."""

import argparse
import json
import math
from pathlib import Path
import signal
from threading import Event, Lock
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateThroughPoses
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


ACTION_NAME = '/stage3/navigate_through_poses'


def pose_stamped(x, y, yaw):
    message = PoseStamped()
    message.header.frame_id = 'map'
    message.pose.position.x = float(x)
    message.pose.position.y = float(y)
    message.pose.orientation.z = math.sin(yaw / 2)
    message.pose.orientation.w = math.cos(yaw / 2)
    return message


def route_goal(reference):
    """First corner arrival, same-position heading change, then the endpoint."""
    start, corner, end = reference['route_xy']
    approach = math.atan2(corner[1] - start[1], corner[0] - start[0])
    departure = math.atan2(end[1] - corner[1], end[0] - corner[0])
    return NavigateThroughPoses.Goal(poses=[pose_stamped(*corner, approach),
                                            pose_stamped(*corner, departure),
                                            pose_stamped(*end, departure)])


def matches_route(goal, expected):
    if goal.behavior_tree or len(goal.poses) != len(expected.poses):
        return False
    for supplied, wanted in zip(goal.poses, expected.poses):
        if supplied.header.frame_id != wanted.header.frame_id:
            return False
        a, b = supplied.pose.position, wanted.pose.position
        if not math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)) <= 1e-6:
            return False
        qa, qb = supplied.pose.orientation, wanted.pose.orientation
        actual = (qa.x, qa.y, qa.z, qa.w)
        target = (qb.x, qb.y, qb.z, qb.w)
        if min(math.dist(actual, target), math.dist(actual, tuple(-v for v in target))) > 1e-6:
            return False
        if not all(math.isfinite(value) for value in actual):
            return False
    return True


class CornerAction(Node):
    def __init__(self, output, reference, execute_route, *, name='stage3_navigation_task'):
        super().__init__(name)
        self.output = output
        self.reference = reference
        self.execute_route = execute_route
        self.expected = route_goal(reference)
        self.lock = Lock()
        self.accepted = False
        self.finishing = False
        self.cancel_seen = Event()
        self.shutdown_requested = Event()
        self.done = Event()
        self.succeeded = False
        self.server = ActionServer(
            self, NavigateThroughPoses, ACTION_NAME, self.execute,
            goal_callback=self.accept_goal, cancel_callback=self.accept_cancel,
            callback_group=ReentrantCallbackGroup())

    def accept_goal(self, request):
        with self.lock:
            if (self.accepted or self.shutdown_requested.is_set() or not self.reference['passed']
                    or not matches_route(request, self.expected)):
                return GoalResponse.REJECT
            self.accepted = True
        return GoalResponse.ACCEPT

    def accept_cancel(self, handle):
        with self.lock:
            if self.finishing:
                return CancelResponse.REJECT
            self.cancel_seen.set()
        return CancelResponse.ACCEPT

    def execute(self, handle):
        started = time.monotonic()
        last_pose = None
        _, corner, end = self.reference['route_xy']

        def feedback(pose, remaining):
            nonlocal last_pose
            last_pose = pose
            message = NavigateThroughPoses.Feedback()
            message.current_pose = pose_stamped(*pose)
            message.current_pose.header.stamp = self.get_clock().now().to_msg()
            message.navigation_time = Duration(seconds=time.monotonic() - started).to_msg()
            message.number_of_poses_remaining = remaining
            if remaining == 3:
                message.distance_remaining = math.dist(pose[:2], corner) + math.dist(corner, end)
            elif remaining == 2:
                message.distance_remaining = math.dist(corner, end)
            elif remaining == 1:
                message.distance_remaining = math.dist(pose[:2], end)
            handle.publish_feedback(message)

        def interrupted():
            return self.cancel_seen.is_set() or self.shutdown_requested.is_set()

        try:
            try:
                report = self.execute_route(interrupted, feedback)
            except Exception as exc:
                report = {'passed': False, 'motion_isolated': False, 'fault': str(exc)}
            with self.lock:
                self.finishing = True
            # Humble updates the goal state just after the cancel callback returns.
            if self.cancel_seen.is_set():
                deadline = time.monotonic() + .25
                while not handle.is_cancel_requested and time.monotonic() < deadline:
                    time.sleep(.005)
            isolated = report.get('motion_isolated') is True
            if handle.is_cancel_requested and isolated:
                transition, status = handle.canceled, GoalStatus.STATUS_CANCELED
            elif report.get('passed') and isolated and not interrupted():
                transition, status = handle.succeed, GoalStatus.STATUS_SUCCEEDED
            else:
                transition, status = handle.abort, GoalStatus.STATUS_ABORTED
            if status == GoalStatus.STATUS_SUCCEEDED and last_pose is not None:
                feedback(report.get('second_leg', {}).get('final_map_xy_yaw', last_pose), 0)
            report.update(passed=status == GoalStatus.STATUS_SUCCEEDED,
                          task_goal_uuid=bytes(handle.goal_id.uuid).hex(), task_status=status,
                          task_cancel_requested=self.cancel_seen.is_set(), task_elapsed_s=time.monotonic()-started)
            (self.output / 'report.json').write_text(json.dumps(report, indent=2))
            transition()
            self.succeeded = report['passed']
            return NavigateThroughPoses.Result()
        finally:
            self.done.set()


def physical_route(output, reference, interrupted, feedback):
    from follow_path import Trial

    trial = Trial(output, cancel_requested=interrupted, task_feedback=feedback)
    try:
        trial.run_corner(reference)
    except (Exception, KeyboardInterrupt) as exc:
        key = 'stop_verification_fault' if 'fault' in trial.report else 'fault'
        trial.report[key] = f'{type(exc).__name__}: {exc}'
    finally:
        trial.destroy_node()
    trial.report['motion_isolated'] = trial.motion_isolated
    return trial.report


def serve(output, reference):
    def run(cancel, feedback):
        return physical_route(output, reference, cancel, feedback)

    node = CornerAction(output, reference, run)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    state = {'deadline': time.monotonic() + 22.}

    def stop(signum, frame):
        node.shutdown_requested.set()
        state['deadline'] = time.monotonic()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while not node.done.is_set() and (node.accepted or time.monotonic() < state['deadline']):
            executor.spin_once(timeout_sec=.1)
        # Allow the result service to respond before closing the one-task server.
        until = time.monotonic() + .6
        while node.done.is_set() and time.monotonic() < until:
            executor.spin_once(timeout_sec=.05)
        return 0 if node.succeeded else 2
    finally:
        node.shutdown_requested.set()
        executor.shutdown(timeout_sec=8.)
        node.server.destroy()
        node.destroy_node()


def call(output, reference):
    node = Node('stage3_navigation_task_client')
    client = ActionClient(node, NavigateThroughPoses, ACTION_NAME)
    handle = None
    result = None
    phases = []

    def feedback(message):
        remaining = message.feedback.number_of_poses_remaining
        if not phases or phases[-1] != remaining:
            phases.append(remaining)
            print(json.dumps({'poses_remaining': remaining}), flush=True)

    def wait(future, seconds):
        rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError('navigation task response timed out')
        return future.result()

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, interrupt)

    try:
        if not client.wait_for_server(timeout_sec=10.):
            raise RuntimeError('navigation task action server unavailable')
        handle = wait(client.send_goal_async(route_goal(reference), feedback_callback=feedback), 4.)
        if not handle.accepted:
            raise RuntimeError('navigation task action rejected')
        result = handle.get_result_async()
        status = wait(result, 65.).status
        record = {'goal_uuid': bytes(handle.goal_id.uuid).hex(), 'status': status, 'phases': phases}
        (output / 'task_client.json').write_text(json.dumps(record, indent=2))
        print(json.dumps(record), flush=True)
        return 0 if status == GoalStatus.STATUS_SUCCEEDED else 2
    finally:
        if handle is not None and handle.accepted and result is not None and not result.done():
            try:
                wait(handle.cancel_goal_async(), 3.)
                wait(result, 7.)
            finally:
                node.destroy_node()
        else:
            node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--call', action='store_true')
    args = parser.parse_args()
    reference = json.loads((args.output / 'corner_plan.json').read_text())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        return call(args.output, reference) if args.call else serve(args.output, reference)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
