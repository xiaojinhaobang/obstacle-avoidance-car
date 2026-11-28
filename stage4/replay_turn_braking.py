"""Compare turn-speed limits on recorded gyro and wheel commands without actuating."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import struct

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
RUNS = (
    ('39.3', 'stage4/results/2026-11-20-jik2jz', 'report.json', 'turn', None),
    ('90', 'stage2/maps/2026-11-19-kNN4ge', 'square.json', 'right_turn', 90.),
    ('90-old', 'stage2/maps/2026-11-19-HtCCPq', 'square.json', 'right_turn', 90.),
    ('93.4', 'stage3/results/2026-11-20-HyXTBm', 'report.json', 'turn', None),
    ('78.2', 'stage3/results/2026-11-20-tAllkB', 'report.json', 'turn', None),
)
ANGLE_RESERVE_DEG = 2.
PRIMARY_HORIZON_S = .45


def clock_offset(bridge):
    # Telemetry and status frames decoded from the same UART read share its
    # receive timestamp. Telemetry stores wall time, status uses monotonic time.
    wall = np.unique([stamp + age for _, stamp, age, *_ in bridge['trace']])
    status = np.asarray([stamp for stamp, _ in bridge['control_status_rows']])
    approximate = wall[-1] - status[-1]
    candidates = Counter()
    for stamp in status:
        lo, hi = np.searchsorted(wall, [stamp + approximate - .20, stamp + approximate + .025])
        candidates.update(round((value - stamp) * 1e6) for value in wall[lo:hi])
    offset_us, matches = candidates.most_common(1)[0]
    if matches < len(status) * .60:
        raise ValueError('too few same-read timestamps to align telemetry with serial commands')
    return offset_us / 1e6, matches


def read_turn(folder, report_name, key, target):
    bridge = json.loads((folder / 'bridge.json').read_text())
    turn = json.loads((folder / report_name).read_text())[key]
    offset, matches = clock_offset(bridge)
    writes = []
    for stamp, state, frame in bridge['command_writes']:
        ls, left, rs, right = struct.unpack('<BHBH', bytes.fromhex(frame)[3:9])
        writes.append((stamp, state, left if ls else -left, right if rs else -right))
    first = next(i for i, (_, _, left, right) in enumerate(writes) if left > 0 and right < 0)
    end = next(i for i in range(first + 1, len(writes)) if writes[i][1] in ('DISABLED', 'SHUTDOWN_ZERO'))
    last = max(i for i in range(first, end) if writes[i][2] or writes[i][3])
    zero_time = writes[last + 1][0]
    track = bridge['config']['track_m']
    command = np.asarray([(stamp - zero_time, math.degrees((left - right) * .001 / track))
                          for stamp, _, left, right in writes[first:last + 2]])
    gyro = np.asarray([row[1:] for row in bridge['trace'] if row[0] == 'imu'])
    stamp = gyro[:, 0] - offset - zero_time
    arrival = stamp + np.maximum(gyro[:, 1], 0.)
    gyro_z_axis = np.asarray(bridge['config']['rotation'][6:9])
    rate = np.degrees(-(gyro[:, 2:5] @ gyro_z_axis))
    angle = np.r_[0., np.cumsum((rate[1:] + rate[:-1]) * np.diff(stamp) / 2.)]
    angle -= np.interp(command[0, 0], stamp, angle)
    if target is None:
        target = turn['requested_right_deg']

    order = np.argsort(arrival, kind='stable')
    indices = np.searchsorted(arrival[order], command[:, 0], side='right') - 1
    if np.any(indices < 0):
        raise ValueError('missing gyro data before a recorded command')
    available = order[indices]
    rate_at_zero = float(np.interp(0., stamp, rate))
    angle_at_zero = float(np.interp(0., stamp, angle))
    tail = float(np.interp(.6, stamp, angle)) - angle_at_zero
    if rate_at_zero <= 0. or tail <= 0.:
        raise ValueError('expected positive rightward motion at the recorded stop')
    return {
        'clock_matches': matches,
        'target_deg': target,
        'recorded_error_deg': turn['heading_error_deg'],
        'remaining_at_zero_deg': target - angle_at_zero,
        'rate_at_zero_deg_s': rate_at_zero,
        'turn_after_zero_over_600ms_deg': tail,
        'equivalent_braking_time_s': tail / rate_at_zero,
        'command_time_s': command[:, 0],
        'old_command_deg_s': command[:, 1],
        'command_step_deg_s': math.degrees(.002 / track),
        'latest_gyro_deg_s': rate[available],
        'remaining_deg': target - angle[available],
    }


def apply_limit(turn, horizon, *, use_measured_rate):
    remaining = turn['remaining_deg']
    old = turn['old_command_deg_s']
    cap = np.maximum(remaining - ANGLE_RESERVE_DEG, 0.) / horizon
    if use_measured_rate:
        # Keep the angle PD's output, but cut more if the measured speed has
        # already exceeded the speed the remaining stopping distance allows.
        cap = np.maximum(0., cap - np.maximum(0., turn['latest_gyro_deg_s'] - cap))
    revised = np.minimum(old, cap)
    changed = old - revised >= turn['command_step_deg_s'] - 1e-9
    first = next((i for i in range(len(changed) - 2) if changed[i:i + 3].all()), None)
    result = {
        'horizon_s': horizon,
        'use_measured_rate': use_measured_rate,
        'changed_packets': int(changed.sum()),
        'first_sustained_change_s_before_old_zero': None,
    }
    if first is not None:
        result.update(first_sustained_change_s_before_old_zero=float(-turn['command_time_s'][first]),
                      angle_remaining_at_first_change_deg=float(remaining[first]),
                      old_command_at_first_change_deg_s=float(old[first]),
                      revised_command_at_first_change_deg_s=float(revised[first]))
    return revised, result


def plot_comparison(output, series):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties

    font = FontProperties(fname='C:/Windows/Fonts/msyh.ttc')
    fig, axes = plt.subplots(2, 1, figsize=(9, 6.2), sharex=True, layout='constrained')
    for ax, (name, turn, revised, result) in zip(axes, series):
        t = turn['command_time_s']
        ax.step(t, turn['old_command_deg_s'], color='#64748b', where='post', lw=1.7, label='原转速指令')
        ax.step(t, revised, color='#1d4ed8', where='post', lw=2.1, label='回放候选指令')
        ax.plot(t, turn['latest_gyro_deg_s'], color='#b45309', lw=1.6, label='原实测角速度')
        ax.axvline(0., color='#64748b', ls='--', alpha=.65)
        lead = result['first_sustained_change_s_before_old_zero']
        if lead is not None:
            ax.axvline(-lead, color='#1d4ed8', ls=':', alpha=.85)
        ax.set_title(f'{name}° 右转', loc='left', fontproperties=font, fontsize=13)
        ax.set_ylabel('°/s')
        ax.set_xlim(-.9, .035)
        ax.set_ylim(-2., 42.)
        ax.grid(alpha=.23)
    axes[0].legend(loc='upper left', ncol=3, prop=font, framealpha=.94)
    axes[-1].set_xlabel('相对原串口持续零速起点的时间 (s)', fontproperties=font)
    fig.savefig(output, dpi=165)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    options = parser.parse_args()
    options.output.mkdir(parents=True, exist_ok=True)
    cases, plots = {}, []
    for name, source, report_name, key, target in RUNS:
        turn = read_turn(ROOT / source, report_name, key, target)
        _, short = apply_limit(turn, .40, use_measured_rate=False)
        capped, same_horizon = apply_limit(turn, PRIMARY_HORIZON_S, use_measured_rate=False)
        revised, primary = apply_limit(turn, PRIMARY_HORIZON_S, use_measured_rate=True)
        primary['extra_reduction_packets_from_measured_rate'] = int(
            np.count_nonzero(capped - revised >= turn['command_step_deg_s'] - 1e-9))
        cases[name] = {key: val for key, val in turn.items() if not isinstance(val, np.ndarray)}
        cases[name].update(source=source, remainder_only_040=short, remainder_only_045=same_horizon,
                           measured_speed_candidate=primary)
        if name in ('39.3', '90'):
            plots.append((name, turn, revised, primary))
    report = {
        'scope': 'recorded sensor and original command replay; no simulation of the changed vehicle response',
        'reserve_deg': ANGLE_RESERVE_DEG,
        'sustained_change_definition': 'at least one wheel speed step of reduction over three consecutive packets',
        'cases': cases,
    }
    (options.output / 'report.json').write_text(json.dumps(report, indent=2))
    plot_comparison(options.output / 'comparison.png', plots)
    for name, case in cases.items():
        lead = case['measured_speed_candidate']['first_sustained_change_s_before_old_zero']
        summary = 'no sustained command reduction' if lead is None else (
            f'first sustained command reduction {lead:.3f} s before old zero')
        print(f'{name}: equivalent braking time {case["equivalent_braking_time_s"]:.3f} s, '
              f'{summary}')


if __name__ == '__main__':
    main()
