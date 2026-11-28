"""Replay the existing lidar guard and FollowPath stop sequence without ROS."""
import ast
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS


ROOT = Path(__file__).resolve().parents[1]


def load(relative, names, namespace):
    source = ROOT / relative
    tree = ast.parse(source.read_text(encoding='utf-8'))
    functions = {node.name: node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)}
    exec(compile(ast.Module(body=[functions[name] for name in names], type_ignores=[]),
                 str(source), 'exec'), namespace)


def scan(barrier_distance=None):
    # An enclosing synthetic room supplies healthy returns on all rays.
    angles = [-math.pi + i * math.tau / 720 for i in range(720)]
    ranges = [1.4 / max(abs(math.cos(a)), abs(math.sin(a))) for a in angles]
    if barrier_distance is not None:
        for i, angle in enumerate(angles):
            if math.cos(angle) > 0:
                distance = (barrier_distance - .035) / math.cos(angle)
                if abs(distance * math.sin(angle)) <= .25:
                    ranges[i] = distance
    return NS(header=NS(frame_id='laser_link', stamp=0), ranges=ranges,
              angle_min=-math.pi, angle_increment=math.tau / 720, range_min=.04, range_max=4.)


def replay(trace):
    outputs, events = [], []
    ticks = 0.
    elapsed = NS(monotonic=lambda: ticks)
    names = dict(math=math, time=elapsed, Time=NS(from_msg=lambda msg: msg))
    load('stage2/square_mapping.py', ['on_scan', 'heading_error'], names)
    load('stage3/follow_path.py',
         ['distance_to_path', 'check_motion_bounds', 'follow_leg', 'stop_motion'], names)
    names.update(FollowPath=NS(Goal=NS), path_digest=lambda path: 'fixture-path',
                 INPUT_TOPIC='/stage3/follow_cmd', MAX_LINEAR=.1, MAX_ANGULAR=.35)

    class Fixture:
        on_scan = names['on_scan']
        check_motion_bounds = names['check_motion_bounds']
        follow_leg = names['follow_leg']
        stop_motion = names['stop_motion']

        def __init__(self):
            self.report = dict(trajectory=[])
            self.pose = (0., 0., 0.)
            self.wheel_nonzero = 0
            self.phase = 'isolated replay'
            self.forward_stop_m = .28
            self.on_scan(scan())
            self.latest_command = NS(linear=NS(x=.055, y=0., z=0.), angular=NS(x=0., y=0., z=.125))
            self.track_client = NS(send_goal_async=lambda goal: NS(
                accepted=True, goal_id=NS(uuid=bytes(16)),
                get_result_async=lambda: NS(done=lambda: False),
                cancel_goal_async=lambda: events.append('cancel')))

        def sample(self):
            row = dict(map_xy_yaw=self.pose)
            self.report['trajectory'].append(row)
            return row

        def command(self, vx=0., wz=0.):
            nonlocal ticks
            outputs.append((ticks, vx, wz))
            ticks += .025
            if len(outputs) == 1:
                self.on_scan(scan(.18))
                events.append('blocked_scan')

        def enable_motion(self, enabled):
            events.append('disable')
            self.status_at = self.wheel_at = ticks
            self.wheel_zero_streak = 8

        def spin_until(self, predicate, timeout):
            return predicate()

        def gate(self):
            return dict(state='DISABLED', mcu=dict(state=2))

        def count_publishers(self, topic):
            return 1

        def check(self):
            pass

        def arm_motion(self):
            self.motion_isolated = False

        def await_result(self, value, timeout):
            return value

        @property
        def command_at(self):
            return ticks

    fixture = Fixture()
    clear = not fixture.forward_blocked and not fixture.turn_blocked
    assert clear
    trip_pose = next(pose for pose in trace if abs(pose[2] - trace[0][2]) > .45)
    fixture.pose = trip_pose
    try:
        fixture.check_motion_bounds(trace[0], 12., 9.)
    except RuntimeError as error:
        stock_rejection = str(error)
    else:
        raise AssertionError('Expected original heading limit to reject the recorded turn')
    fixture.pose = (0., 0., 0.)
    report = dict(controller_path_sha256='fixture-path', goal_xy=(2., 0.),
                  controller_path_points=[(0., 0.), (2., 0.)])
    fixture.follow_leg(object(), report, 9.)
    assert fixture.report['fault'] == 'RuntimeError: lidar clearance guard triggered'
    assert outputs[0][1:] == (.055, .125) and all(row[1:] == (0., 0.) for row in outputs[1:])
    assert events == ['blocked_scan', 'disable', 'cancel'] and fixture.motion_isolated
    return dict(stock_heading_rejection=stock_rejection, stock_heading_trip_pose=trip_pose,
                clear_scan_passed=clear, injected_scan_forward_blocked=fixture.forward_blocked,
                injected_scan_turn_blocked=fixture.turn_blocked, fault=fixture.report['fault'],
                clock_is_simulated=True,
                output_trace=outputs, events=events, hardware_connected=False)


if __name__ == '__main__':
    folder = ROOT / 'stage4/results/2026-11-21-obstacle-bypass'
    trace = json.loads((folder / 'tracking-injected-obstacle.json').read_text())['trace']
    result = replay(trace)
    (folder / 'lidar-guard-replay.json').write_text(json.dumps(result, indent=2) + '\n')
    print(result['fault'], result['stock_heading_rejection'], result['events'])
