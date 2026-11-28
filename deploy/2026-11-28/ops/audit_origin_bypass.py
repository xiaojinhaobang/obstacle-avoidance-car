import hashlib
import importlib.util
import json
import math
import re
from pathlib import Path

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / 'stage4/results/2026-11-21-obstacle-bypass'
OUTPUT = ROOT / 'stage4/results/2026-11-22-origin-bypass-audit.json'
inputs = {}


def load(name):
    path = SOURCE / name
    inputs[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    return path


def read_json(name):
    return json.loads(load(name).read_text(encoding='utf-8'))


def lengths(points):
    return np.linalg.norm(np.diff(points, axis=0), axis=1)


def densify(points, step=0.005):
    counts = np.maximum(1, np.ceil(lengths(points) / step).astype(int))
    return np.vstack([
        *(np.linspace(a, b, count, endpoint=False)
          for a, b, count in zip(points, points[1:], counts)),
        points[-1],
    ])


def path_deviation(trace, path):
    starts = path[:-1]
    vectors = np.diff(path, axis=0)
    denominators = np.sum(vectors ** 2, axis=1)
    starts, vectors = starts[denominators > 0], vectors[denominators > 0]
    delta = trace[:, None] - starts
    along = np.clip(np.sum(delta * vectors, axis=2) / denominators[denominators > 0], 0, 1)
    distances = np.linalg.norm(delta - vectors * along[:, :, None], axis=2).min(axis=1)
    index = int(np.argmax(distances))
    return {'max_m': float(distances[index]), 'trace_xy_m': trace[index].tolist()}


def clearance(points, centers, cell_size, radius):
    # Euclidean distance from each sampled center to the nearest closed grid square.
    nearest = np.array([
        np.linalg.norm(np.maximum(np.abs(centers - point) - cell_size / 2, 0), axis=1).min()
        for point in points
    ])
    index = int(np.argmin(nearest))
    # Every point along the sampled polyline is within half a sample spacing.
    return {'lower_bound_m': float(nearest[index] - radius - lengths(points).max() / 2),
            'closest_sample_xy_m': points[index].tolist()}


def terminal_zero(commands):
    values = np.asarray(commands)
    assert (np.diff(values[:, 0]) > 0).all()
    after_nonzero = np.flatnonzero(np.any(values[:, 1:] != 0, axis=1))[-1] + 1
    assert after_nonzero < len(values) and not np.any(values[after_nonzero:, 1:])
    return float(values[after_nonzero, 0])


plan = read_json('origin-board-plan.json')
clear = read_json('origin-clear-plan.json')
history = read_json('origin-board-tracking.json')
comparison = read_json('origin-planning-comparison.json')
log = load('origin-board-tracking.log').read_text(encoding='utf-8')
assert 'Reached the goal!' in log and 'RegulatedPurePursuitController' in log
log_time = lambda snippet: float(re.search(r'\[(\d+\.\d+)\].*' + snippet, log).group(1))
config = yaml.safe_load(load('controller-finish-heading.yaml').read_text(encoding='utf-8'))
goal_checker = config['controller_server']['ros__parameters']['short_goal']
costmap = config['local_costmap']['local_costmap']['ros__parameters']
half_extents = np.abs(yaml.safe_load(costmap['footprint'])).max(axis=0)
radius = float(np.linalg.norm(half_extents + costmap['footprint_padding']))
assert math.isclose(radius, history['padded_radius_m'])

with np.load(load('origin-board-tracking-map.npz')) as data:
    grid, origin, size, board = data['grid'], data['origin'], float(data['resolution']), data['board']
rows, cols = np.nonzero(grid)
nonfree = origin + (np.column_stack([cols, rows]) + 0.5) * size
board_cols, board_rows = np.floor((board - origin) / size).astype(int).T
assert len(np.unique(board, axis=0)) == 4 and (grid[board_rows, board_cols] == 100).all()
assert dict(zip(*np.unique(grid, return_counts=True))) == {int(k): v for k, v in plan['map_counts'].items()}

path = np.asarray(plan['path_points'])
trace = np.asarray(history['trace'])
xy = trace[:, :2]
assert len(path) == history['path_points'] == 41 and plan['velocity_publishers'] == 0
assert np.allclose(trace[0], plan['recorded_start_xy_yaw']) and np.allclose(trace[-1], history['final_pose'])
assert np.allclose(path[-1], plan['goal_xy']) and clear['goal_xy'] == plan['goal_xy']
assert math.isclose(float(lengths(path).sum()), plan['path_length_m'])
position_error = float(np.linalg.norm(xy[-1] - path[-1]))
yaw_error = abs(math.remainder(trace[-1, 2], math.tau))
assert history['status'] == 4 and position_error <= goal_checker['xy_goal_tolerance']
assert yaw_error <= goal_checker['yaw_goal_tolerance'] and history['post_zero_observation_s'] >= 1
assert math.isclose(position_error, history['goal_position_error_m'])
assert math.isclose(yaw_error, history['goal_yaw_error_rad'])

trace_map = clearance(xy, nonfree, size, radius)
trace_board = clearance(xy, board, size, radius)
assert math.isclose(trace_map['lower_bound_m'], history['map_nonfree_clearance_lower_bound_m'])
assert math.isclose(trace_board['lower_bound_m'], history['map_board_clearance_lower_bound_m'])
plan_map = clearance(densify(path), nonfree, size, radius)
original_board = clearance(densify(np.asarray(clear['path_points'])), board, size, radius)
assert abs(plan_map['lower_bound_m'] - comparison['board']['all_nonfree_clearance_lower_bound_m']) < 0.001
assert abs(original_board['lower_bound_m'] - comparison['clear']['board_clearance_lower_bound_m']) < 0.001
assert original_board['lower_bound_m'] < 0 < plan_map['lower_bound_m']
assert trace_map['lower_bound_m'] > 0 and trace_board['lower_bound_m'] > 0
upper = origin + np.array(grid.shape[::-1]) * size
assert float(np.minimum(xy - origin, upper - xy).min()) - radius - lengths(xy).max() / 2 > trace_map['lower_bound_m']

guard_script = ROOT / 'stage4/check_bypass_lidar_guard.py'
spec = importlib.util.spec_from_file_location('guard_replay', guard_script)
guard_replay = importlib.util.module_from_spec(spec)
spec.loader.exec_module(guard_replay)
heading_and_guard = guard_replay.replay(history['trace'])
assert np.allclose(heading_and_guard['stock_heading_trip_pose'][:2], xy[0])
heading_change = np.arctan2(np.sin(trace[:, 2] - trace[0, 2]), np.cos(trace[:, 2] - trace[0, 2]))
follow_source = ROOT / 'stage3/follow_path.py'
follow_text = follow_source.read_text(encoding='utf-8')
legacy_turn_limit = float(re.search(r'^MAX_ANGULAR\s*=\s*([.\d]+)', follow_text, re.M).group(1))
legacy_deadline = float(re.search(r'until = action_started \+ ([.\d]+)', follow_text).group(1))
max_raw_angular = float(np.max(np.abs(np.asarray(history['commands'])[:, 2])))

faults = {}
for label, name, field, status in [
    ('new_obstacle', 'tracking-guard-obstacle', 'injection_to_zero_ms', 6),
    ('scan_dropout', 'tracking-guard-scan-drop', 'last_scan_to_zero_ms', 6),
    ('command_dropout', 'tracking-guard-command-drop-final', 'last_command_to_zero_ms', 6),
    ('dual_dropout', 'tracking-guard-dual-drop', 'last_scan_to_zero_ms', 6),
    ('cancel', 'tracking-shift-left-cancel', 'cancel_to_zero_ms', 5),
]:
    fault = read_json(name + '.json')
    assert fault['status'] == status and fault['post_zero_observation_s'] >= 1
    terminal_zero(fault['commands'])
    faults[label] = {field: fault[field], 'status': status,
                     'post_zero_observation_s': fault['post_zero_observation_s']}

result = {
    'source_directory': SOURCE.relative_to(ROOT).as_posix(),
    'scope': 'Reanalysis of saved Nav2 RPP simulated run on 1FAIkF with recorded board cells. '
             'No newly executed ROS or hardware test. Distances apply to sampled polylines, '
             'a padded footprint circumcircle, and the saved grid, before field uncertainty.',
    'inputs_sha256': inputs,
    'baseline': {'status': history['status'], 'path_points': len(path), 'trace_points': len(trace),
                 'planned_length_m': float(lengths(path).sum()), 'trace_length_m': float(lengths(xy).sum()),
                 'controller_elapsed_s': log_time('Reached the goal!') - log_time('Received a goal'),
                 'terminal_zero_s_from_fixture_reference': terminal_zero(history['commands']),
                 'post_zero_observation_s': history['post_zero_observation_s'],
                 'goal_position_error_m': position_error, 'goal_yaw_error_deg': math.degrees(yaw_error),
                 'goal_checker_xy_tolerance_m': goal_checker['xy_goal_tolerance'],
                 'goal_checker_yaw_tolerance_deg': math.degrees(goal_checker['yaw_goal_tolerance']),
                 'trace_to_plan_deviation': path_deviation(xy, path),
                 'map_clearance': trace_map, 'board_clearance': trace_board,
                 'planned_map_clearance': plan_map, 'original_route_board_control': original_board,
                 'padded_radius_m': radius, 'max_heading_change_deg': math.degrees(np.abs(heading_change).max()),
                 'max_raw_rpp_angular_rad_s': max_raw_angular},
    'offline_legacy_heading_gate_and_synthetic_obstacle': heading_and_guard,
    'legacy_straight_runner_limits': {'deadline_s': legacy_deadline, 'angular_rad_s': legacy_turn_limit},
    'historical_fault_checks_on_synthetic_map': faults,
}
with OUTPUT.open('w', encoding='utf-8') as file:
    json.dump(result, file, indent=2)
    file.write('\n')
print(json.dumps(result['baseline'], indent=2))
print(heading_and_guard['stock_heading_rejection'], heading_and_guard['events'])
