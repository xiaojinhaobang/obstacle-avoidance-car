"""Start one continuous task on a separately launched ROS graph."""
import argparse
import json
import math
import signal
from pathlib import Path
from threading import Event

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.signals import SignalHandlerOptions

from continuous_bypass_task import run_crossing_trial, run_early_trial, run_task
from continuous_ros_adapter import ContinuousAdapter


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='Directory containing localization.json')
    parser.add_argument('goal_x', type=float)
    parser.add_argument('goal_y', type=float)
    parser.add_argument('--execute', action='store_true', help='Authorize the entry point to request motion')
    parser.add_argument('--early-bypass', action='store_true',
                        help='Preflight direct Hybrid A* planning from the current heading')
    parser.add_argument('--crossing-stop', action='store_true',
                        help='Run one straight approach and stop at the first obstruction')
    parser.add_argument('--short-straight', action='store_true',
                        help='Check or run one 0.25 m approach at 0.08 m/s')
    parser.add_argument('--replan-after-stop', action='store_true',
                        help='After a crossing stop, save a checked route without following it')
    parser.add_argument('--live-replan', action='store_true',
                        help='Use 0.08 m/s approach and plan on the live post-stop costmap')
    parser.add_argument('--follow-after-stop', action='store_true',
                        help='After a checked live replan, follow the path and verify final stop')
    parser.add_argument('--person-obstacle', action='store_true',
                        help='Keep 20 cm omni clearance and forbid observed-contact planning')
    parser.add_argument('--resume-stopped-bypass', action='store_true',
                        help='Recheck the present stopped position and run one bypass')
    parser.add_argument('--via', nargs=3, type=float, action='append', metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--goal-yaw', type=float, default=0.,
                        help='Map heading in radians')
    parser.add_argument('--max-static-path-m', type=float, default=.85)
    parser.add_argument('--long-arc', action='store_true',
                        help='Use the bounded two-waypoint arc profile')
    args = parser.parse_args()
    if args.resume_stopped_bypass and (args.crossing_stop or args.short_straight or args.early_bypass
                                       or args.live_replan or args.replan_after_stop or args.follow_after_stop
                                       or args.long_arc or args.via):
        parser.error('--resume-stopped-bypass is a separate trial mode')
    if args.short_straight and (args.crossing_stop or args.early_bypass
                                or args.replan_after_stop or args.long_arc or args.via):
        parser.error('--short-straight is a separate trial mode')
    if args.replan_after_stop and not args.crossing_stop:
        parser.error('--replan-after-stop requires --crossing-stop')
    if args.live_replan and not (args.crossing_stop and args.replan_after_stop):
        parser.error('--live-replan requires --crossing-stop and --replan-after-stop')
    if args.follow_after_stop and not args.live_replan:
        parser.error('--follow-after-stop requires --live-replan')
    if args.person_obstacle and not args.follow_after_stop:
        parser.error('--person-obstacle requires --follow-after-stop')
    if args.crossing_stop and args.early_bypass:
        parser.error('--crossing-stop cannot be combined with --early-bypass')
    if args.long_arc and (not args.early_bypass or len(args.via or ()) != 2
                          or args.max_static_path_m != .85):
        parser.error('--long-arc requires --early-bypass and exactly two --via poses')
    if not .85 <= args.max_static_path_m <= 1.20 or (
            args.max_static_path_m != .85 and (args.execute or not args.early_bypass)):
        parser.error('--max-static-path-m must be 0.85–1.20 m and is configurable only in static preflight')
    if not math.isfinite(args.goal_yaw) or (args.goal_yaw and
                                            (not args.early_bypass or
                                             (args.execute and not args.long_arc))):
        parser.error('A nonzero --goal-yaw requires static preflight or --long-arc')
    if args.via and (not args.early_bypass or len(args.via) > 2 or
                     not all(math.isfinite(v) for pose in args.via for v in pose)):
        parser.error('--via requires --early-bypass and accepts up to two finite poses')
    if not all(map(math.isfinite, (args.goal_x, args.goal_y))):
        parser.error('Goal coordinates must be finite')
    if not (args.output / 'localization.json').is_file():
        parser.error('Expected localization.json in the trial directory')

    cancelled = Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda *_: cancelled.set())
    signal.signal(signal.SIGTERM, lambda *_: cancelled.set())
    node = None
    report = {'passed': False}
    try:
        node = ContinuousAdapter(args.output, cancel_requested=cancelled.is_set)
        if args.live_replan:
            node.forward_stop_m = .43
            node.report['forward_stop_m'] = node.forward_stop_m
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.pose.position.x = args.goal_x
        goal.pose.position.y = args.goal_y
        goal.pose.orientation.z = math.sin(args.goal_yaw / 2)
        goal.pose.orientation.w = math.cos(args.goal_yaw / 2)
        if args.resume_stopped_bypass:
            report['mode'] = 'resume-stopped-bypass'
            node.forward_stop_m = .20
            node.prepare()
            if not node.spin_until(lambda: node.wheel_zero_streak >= 8, 2.):
                raise RuntimeError('Stopped encoder frames unavailable')
            node.last_stop_stamp_ns = node.get_clock().now().nanoseconds
            observation = node.capture_post_stop_obstacle(forward_limit=.50)
            path, report['plan'] = node.replan(goal, observation, planner_id='Hybrid15',
                                                split_inflation=True, tracking_margin_m=0.,
                                                allow_observed_contact=True)
            report['path_xy'] = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
            node.prepare_bypass_tracking()
            if args.execute:
                try:
                    report['tracking'] = node.follow_path(path, bypass_trial=True)
                finally:
                    report['final_stop'] = node.stop_and_isolate()
                if not all(report['final_stop'].values()) or not all(report['tracking'].values()):
                    raise RuntimeError('Bypass tracking or final stop failed')
                report['parked_goal'] = node.verify_parked_goal(goal)
            report['passed'] = True
        elif args.short_straight:
            report['mode'] = 'short-straight'
            if args.execute:
                try:
                    report['outcome'] = node.approach(None, short_straight=True)
                finally:
                    if not node.motion_isolated:
                        report['stop'] = node.stop_and_isolate()
                report['passed'] = (report['outcome'] == 'distance'
                                    and bool(report.get('stop'))
                                    and all(report['stop'].values()))
            else:
                node.prepare_short_straight()
                report['passed'] = True
        elif args.early_bypass:
            via = []
            for x, y, heading in args.via or ():
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.pose.position.x, pose.pose.position.y = x, y
                pose.pose.orientation.z = math.sin(heading / 2)
                pose.pose.orientation.w = math.cos(heading / 2)
                via.append(pose)
            if args.execute:
                report = run_early_trial(node, goal, via=via or None, long_arc=args.long_arc)
            else:
                _, plan = node.prepare_early_bypass(
                    goal, via=via, max_path_m=node.LONG_ARC_PATH_M if args.long_arc
                    else args.max_static_path_m)
                report = {'passed': True, 'mode': 'early-preflight', 'plan': plan}
        elif args.crossing_stop:
            approach_goal = None if args.replan_after_stop else goal
            if args.execute:
                report = run_crossing_trial(
                    node, approach_goal, goal, replan_after_stop=args.replan_after_stop,
                    live_replan=args.live_replan, follow_after_stop=args.follow_after_stop,
                    person_obstacle=args.person_obstacle)
            else:
                if args.live_replan:
                    node.prepare_short_straight(distance_m=.30)
                else:
                    node.prepare_approach(approach_goal)
                report = {'passed': True, 'mode': 'crossing-preflight'}
        elif args.execute:
            report = run_task(node, goal, verify_parked_goal=node.verify_parked_goal)
        else:
            node.prepare()
            report = {'passed': True, 'mode': 'preflight'}
    except (Exception, KeyboardInterrupt) as error:
        report['fault'] = f'{type(error).__name__}: {error}'
    finally:
        if node is not None:
            report['adapter'] = node.report
            node.destroy_node()
        rclpy.shutdown()
        (args.output / 'continuous-task.json').write_text(json.dumps(report, indent=2) + '\n')
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
