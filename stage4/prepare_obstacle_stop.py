"""Add observation and an obstacle-presence preflight to a trial copy of SquareRun."""

import argparse
import ast
from pathlib import Path


def replace_once(source, old, new):
    if source.count(old) != 1:
        raise ValueError(f'Unexpected trial source, expected one anchor: {old!r}')
    return source.replace(old, new, 1)


def instrument(source):
    source = replace_once(source,
        '        self.scan_at = time.monotonic()\n',
        '''        self.scan_at = time.monotonic()
        # Record in base coordinates; keep the original collision guard unchanged.
        ahead_points = []
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min <= distance < scan.range_max:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            x = .035 + distance * math.cos(angle)
            y = distance * math.sin(angle)
            if 0. <= x <= .80 and abs(y) < .13:
                ahead_points.append(x)
        obstacle_band = sum(.50 <= x <= .72 for x in ahead_points)
        self.report.setdefault('obstacle_scans', []).append({
            'mono_s': self.scan_at, 'nearest_x_m': min(ahead_points, default=None),
            'band_returns': obstacle_band, 'forward_blocked': self.forward_blocked,
            'turn_blocked': self.turn_blocked, 'pose': self.pose,
        })
''')
    source = replace_once(source,
        "            if self.forward_blocked or self.turn_blocked:\n                raise RuntimeError('lidar found insufficient forward clearance')\n",
        "            if self.forward_blocked or self.turn_blocked:\n"
        "                self.report['obstacle_stop_detected_mono_s'] = time.monotonic()\n"
        "                self.report['obstacle_stop_pose'] = self.pose\n"
        "                raise RuntimeError('lidar found insufficient forward clearance')\n")
    anchor = "        try:\n            self.arm_motion()\n            if mode == 'corner':\n"
    replacement = '''        if mode == 'straight':
            # Confirm a stable obstacle in the specified band without arming.
            initial_scans = len(self.report.get('obstacle_scans', []))
            deadline = time.monotonic() + 3.
            while time.monotonic() < deadline and rclpy.ok():
                self.check(actuating=False)
                rclpy.spin_once(self, timeout_sec=.05)
            samples = self.report.get('obstacle_scans', [])[initial_scans:]
            self.report['obstacle_preflight_frames'] = len(samples)
            if (len(samples) < 25 or any(s['band_returns'] < 3 or s['forward_blocked']
                                        or s['turn_blocked'] for s in samples)):
                raise RuntimeError('stationary obstacle presence or clearance preflight failed')
        try:
            self.arm_motion()
            if mode == 'corner':
'''
    source = replace_once(source, anchor, replacement)
    ast.parse(source)
    return source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    source = args.input.read_text(encoding='utf-8')
    if args.output.exists():
        parser.error('output already exists')
    args.output.write_text(instrument(source), encoding='utf-8')


if __name__ == '__main__':
    main()
