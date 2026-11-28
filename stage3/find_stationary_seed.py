"""Find candidate AMCL seeds by matching stationary lidar endpoints to a fixed map."""

import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.optimize import minimize

from analyze_nearby_cells import StageMap, rotate


def angle_difference(a, b):
    return (a - b + np.pi) % (2 * np.pi) - np.pi


def scan_endpoints(ranges, angles, minimum, maximum):
    valid = np.isfinite(ranges) & (ranges >= minimum) & (ranges < maximum)
    return ranges[valid, None] * np.column_stack((np.cos(angles[valid]), np.sin(angles[valid])))


def search(map_path, capture_path):
    grid = StageMap(map_path)
    resolution = grid.resolution
    with np.load(capture_path, allow_pickle=False) as data:
        ranges = data['ranges']
        angles = data['angle_min'] + data['angle_increment'] * np.arange(ranges.shape[1])
        minimum, maximum = float(data['range_min']), float(data['range_max'])
        base = data['base_xy_yaw'][0]
        laser = data['laser_xy_yaw'][0]
    mount_xy = rotate(laser[:2] - base[:2], -base[2])
    mount_yaw = angle_difference(laser[2], base[2])
    beams = scan_endpoints(ranges[0, ::9], angles[::9], minimum, maximum)
    if len(beams) < 50:
        raise RuntimeError('insufficient finite lidar endpoints for map search')
    endpoints = mount_xy + rotate(beams, mount_yaw)

    distance = distance_transform_edt(grid.pixels != 0) * resolution
    likelihood = np.exp(-0.5 * (distance / .09)**2)
    rows, cols = np.where(grid.pixels == 254)
    keep = (rows % 2 == 0) & (cols % 2 == 0)
    cells = np.column_stack((cols[keep], rows[keep]))
    centers = (cells + .5) * resolution
    headings = np.deg2rad(np.arange(-180., 180., 5.))
    scores = np.empty((len(headings), len(centers)))
    height, width = likelihood.shape
    for index, heading in enumerate(headings):
        offsets = np.floor(rotate(endpoints, heading) / resolution + .5).astype(int)
        col, row = (cells[:, None, :] + offsets).transpose(2, 0, 1)
        valid = (row >= 0) & (row < height) & (col >= 0) & (col < width)
        values = likelihood[np.clip(row, 0, height-1), np.clip(col, 0, width-1)]
        scores[index] = (values * valid).mean(axis=1)

    def sample(image, robot_pose, points):
        xy = robot_pose[:2] + rotate(points, robot_pose[2])
        coordinates = (xy / resolution - .5).T[::-1]
        return map_coordinates(image, coordinates, order=1, mode='constant', cval=0.)

    def objective(pose):
        col, row = np.floor(pose[:2] / resolution).astype(int)
        if not (0 <= row < height and 0 <= col < width and grid.pixels[row, col] == 254):
            return 1.
        return -sample(likelihood, pose, endpoints).mean()

    candidates = []
    for ranked in np.argsort(scores.ravel())[::-1]:
        angle_idx, cell_idx = divmod(ranked, len(centers))
        pose = np.r_[centers[cell_idx], headings[angle_idx]]
        if any(np.linalg.norm(pose[:2] - prior[:2]) < .45
               and abs(angle_difference(pose[2], prior[2])) < math.radians(20)
               for prior in candidates):
            continue
        candidates.append(pose)
        if len(candidates) == 12:
            break

    holdout = [mount_xy + rotate(scan_endpoints(scan[4::9], angles[4::9], minimum, maximum),
                                 mount_yaw) for scan in ranges[12::8]]
    results = []
    for pose in candidates:
        radius = np.array([.14, .14, math.radians(8)])
        bounds = list(zip(pose - radius, pose + radius))
        fitted = minimize(objective, pose, method='Powell', bounds=bounds).x
        if objective(fitted) >= objective(pose):
            fitted = pose
        world_xy = rotate(fitted[:2], grid.yaw) + grid.origin
        wall_nearby = (distance <= .15 + 1e-6).astype(float)
        scores = [sample(likelihood, fitted, frame).mean() for frame in holdout if len(frame)]
        hit_rates = [(sample(wall_nearby, fitted, frame) >= .5).mean()
                     for frame in holdout if len(frame)]
        results.append({'base_xy_yaw': [*world_xy, angle_difference(fitted[2] + grid.yaw, 0.)],
                        'holdout_score': float(np.median(scores)),
                        'holdout_fraction_within_15cm': float(np.median(hit_rates))})
    return sorted(results, key=lambda result: result['holdout_score'], reverse=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('map', 'capture', 'report'):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    results = search(args.map, args.capture)
    args.report.write_text(json.dumps(results, indent=2, allow_nan=False), encoding='utf-8')
    for result in results[:4]:
        print(result)
