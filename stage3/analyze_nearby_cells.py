"""Compare stationary, map-registered lidar scans to occupied Stage 3 map cells."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
import yaml


SEARCH_RADIUS = 0.32
ENDPOINT_NEAR_RADIUS = 0.075
BEYOND_EXIT = 0.10


def rotate(xy, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.asarray(xy) @ np.array([[c, s], [-s, c]])


class StageMap:
    def __init__(self, path):
        cfg = yaml.safe_load(path.read_text(encoding='utf-8'))
        self.origin = np.array(cfg['origin'][:2])
        self.yaw = cfg['origin'][2]
        self.resolution = cfg['resolution']
        with Image.open(path.parent / cfg['image']) as pgm:
            self.pixels = np.flipud(np.asarray(pgm.convert('L')))
        # Both Stage 2 exporter palettes use 0 and 254 for occupied and free.
        # The older PGM used 205 for unknown, which Nav2 can misread as free.
        if not np.isin(self.pixels, [0, 128, 205, 254]).all():
            raise ValueError(f'Unexpected map palette in {path}')

    def local(self, xy):
        return rotate(xy - self.origin, -self.yaw)

    def state_at(self, xy):
        col, row = np.floor(self.local(xy) / self.resolution).astype(int)
        if not (0 <= col < self.pixels.shape[1] and 0 <= row < self.pixels.shape[0]):
            return {'state': 'outside'}
        pixel = int(self.pixels[row, col])
        return {'state': {0: 'occupied', 254: 'free'}.get(pixel, 'unknown'),
                'pixel': pixel, 'col_row': [int(col), int(row)]}


def intersections(origin, directions, low, high):
    """Distance interval along each ray inside an axis-aligned box."""
    enter = np.zeros(len(directions))
    leave = np.full(len(directions), np.inf)
    for axis in range(2):
        direction = directions[:, axis]
        moving = np.abs(direction) > 1e-12
        first = np.divide(low[axis] - origin[axis], direction, where=moving,
                          out=np.zeros_like(direction))
        last = np.divide(high[axis] - origin[axis], direction, where=moving,
                         out=np.zeros_like(direction))
        enter = np.maximum(enter, np.where(moving, np.minimum(first, last), -np.inf))
        leave = np.minimum(leave, np.where(moving, np.maximum(first, last), np.inf))
        if not low[axis] <= origin[axis] <= high[axis]:
            leave[~moving] = -np.inf
    return enter, leave


def audit_cell(grid, initial, col, row, base, scans, laser, angles, rmin, rmax):
    resolution = grid.resolution
    low = np.array([col, row]) * resolution
    high = low + resolution
    center = (low + high) / 2
    center_map = rotate(center, grid.yaw) + grid.origin
    per_scan = {key: [] for key in ('observable_directions', 'valid_intersecting_beams',
                                    'hit', 'near', 'through', 'through_core')}
    for ranges, (x, y, heading) in zip(scans, laser):
        origin = grid.local(np.array([x, y]))
        directions = np.column_stack((np.cos(heading - grid.yaw + angles),
                                      np.sin(heading - grid.yaw + angles)))
        valid = np.isfinite(ranges) & (ranges >= rmin) & (ranges < rmax)
        enter, leave = intersections(origin, directions, low, high)
        observable = np.minimum(leave, rmax) > np.maximum(enter, rmin) + 1e-8
        through = observable & valid & (ranges > leave + BEYOND_EXIT)
        # Inner half-size square excludes rays that only clip a cell corner.
        core_enter, core_leave = intersections(origin, directions, low + resolution / 4,
                                                high - resolution / 4)
        core = core_leave > np.maximum(core_enter, rmin) + 1e-8
        endpoints = origin + ranges[valid, None] * directions[valid]
        hits = ((endpoints >= low) & (endpoints < high)).all(axis=1)
        near = np.linalg.norm(endpoints - center, axis=1) <= ENDPOINT_NEAR_RADIUS
        for key, mask in zip(per_scan, (observable, valid & observable, hits, near, through,
                                        through & core)):
            per_scan[key].append(int(np.count_nonzero(mask)))
    frames = {key: sum(v > 0 for v in values) for key, values in per_scan.items()}
    if frames['hit'] and frames['through_core']:
        evidence = 'both_in_cell_returns_and_core_traversals'
    elif frames['hit']:
        evidence = 'in_cell_returns'
    elif frames['through_core'] >= 0.8 * len(scans):
        evidence = 'repeated_core_traversals_without_in_cell_return'
    elif frames['through']:
        evidence = 'partial_traversal_evidence'
    else:
        evidence = 'no_demonstrated_traversal_or_in_cell_return'
    return {'col_row': [int(col), int(row)], 'center_map_xy_m': center_map.tolist(),
            'distance_from_first_base_m': float(np.linalg.norm(center_map - base)),
            'distance_from_first_laser_m': float(np.linalg.norm(center_map - laser[0, :2])),
            'initial_at_center': initial.state_at(center_map), 'frames_with': frames,
            'total_beams': {key: sum(v) for key, v in per_scan.items()},
            'per_scan_beam_counts': per_scan, 'scan_evidence': evidence}


def analyze(source, map_path, initial_path):
    grid, initial = StageMap(map_path), StageMap(initial_path)
    with np.load(source, allow_pickle=False) as data:
        scans, laser, base, stamps = (data[key] for key in
                                      ('ranges', 'laser_xy_yaw', 'base_xy_yaw', 'stamp_ns'))
        amin, step, rmin, rmax = (float(data[key].item()) for key in
                                  ('angle_min', 'angle_increment', 'range_min', 'range_max'))
    if (scans.ndim != 2 or not all(scans.shape) or not 0 <= rmin < rmax
            or not all(map(math.isfinite, (amin, step, rmin, rmax))) or step == 0
            or laser.shape != (len(scans), 3) or base.shape != laser.shape
            or not np.isfinite(laser).all() or not np.isfinite(base).all()
            or stamps.shape != (len(scans),) or np.any(np.diff(stamps) <= 0)):
        raise ValueError('Invalid scan geometry, pose or time series')
    base_xy = base[0, :2]
    rows, cols = np.where(grid.pixels == 0)
    centers = (np.column_stack((cols, rows)) + .5) * grid.resolution
    close = np.linalg.norm(centers - grid.local(base_xy), axis=1) <= SEARCH_RADIUS
    angles = amin + step * np.arange(scans.shape[1])
    results = [audit_cell(grid, initial, col, row, base_xy, scans, laser, angles, rmin, rmax)
               for row, col in zip(rows[close], cols[close])]
    valid = np.isfinite(scans) & (scans >= rmin) & (scans < rmax)
    return {'scan_count': len(scans), 'beams_per_scan': int(scans.shape[1]),
            'span_s': float((stamps[-1] - stamps[0]) * 1e-9), 'range_m': [rmin, rmax],
            'closest_valid_return_m': float(scans[valid].min()) if valid.any() else None,
            'stamp_ns': stamps.tolist(), 'search_radius_m': SEARCH_RADIUS,
            'near_endpoint_radius_m': ENDPOINT_NEAR_RADIUS, 'through_margin_m': BEYOND_EXIT,
            'resolution_m': grid.resolution, 'first_base_xy_yaw': base[0].tolist(),
            'max_base_translation_from_first_m': float(np.linalg.norm(base[:, :2] - base_xy, axis=1).max()),
            'cells': sorted(results, key=lambda entry: entry['distance_from_first_base_m'])}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('capture', 'map', 'initial', 'report'):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    report = analyze(args.capture, args.map, args.initial)
    args.report.write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
    for cell in report['cells']:
        print(cell['col_row'], cell['scan_evidence'], cell['frames_with'])
