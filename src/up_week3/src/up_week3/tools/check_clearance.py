#!/usr/bin/env python3
"""Check recorded hull poses against the simulated wall and panel geometry."""

import csv
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np


def vector(node, field):
    return tuple(map(float, node.findtext(field).split()))


def obstacles(world):
    for model in ET.parse(world).findall('world/model'):
        if not model.get('name').startswith(('wall_', 'red_target', 'distractor_')):
            continue
        x, y, _, _, _, yaw = vector(model, 'pose')
        width, length, _ = vector(model, 'link/collision/geometry/box/size')
        c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
        yield x, y, (c * width + s * length) / 2, (s * width + c * length) / 2


def clearance(samples, world, collision):
    """Return the smallest separating-axis gap over every sampled pose.

    The walls and panels in the generated mazes are axis-aligned. A positive
    gap is a lower bound on their Euclidean separation from the hull.
    """
    ox, oy, *_ = vector(collision, 'pose')
    hx, hy, _ = (side / 2 for side in vector(collision, 'geometry/box/size'))
    x, y, yaw = (samples[key] for key in ('true_x', 'true_y', 'true_yaw'))
    c, s = np.cos(yaw), np.sin(yaw)
    centre_x, centre_y = x + ox * c - oy * s, y + ox * s + oy * c
    gaps = []
    for wx, wy, whx, why in obstacles(world):
        dx, dy = centre_x - wx, centre_y - wy
        gaps.append(np.maximum.reduce([
            abs(dx) - whx - hx * abs(c) - hy * abs(s),
            abs(dy) - why - hx * abs(s) - hy * abs(c),
            abs(dx * c + dy * s) - hx - whx * abs(c) - why * abs(s),
            abs(dy * c - dx * s) - hy - whx * abs(s) - why * abs(c),
        ]))
    return float(np.min(gaps))


def main():
    if len(sys.argv) != 2:
        raise SystemExit('Usage: python3 tools/check_clearance.py <benchmark-dir>')
    package = Path(__file__).resolve().parents[1]
    model = package / 'models/auv/model.sdf'
    collision = ET.parse(model).find('model/link/collision')
    paths = sorted(Path(sys.argv[1]).rglob('maze*.csv'))
    if not paths:
        raise SystemExit('No trajectory CSV files found')
    print('run,minimum_sample_gap_m,max_time_gap_s,conservative_gap_m')
    for path in paths:
        with path.open() as stream:
            records = list(csv.DictReader(stream))
        keys = ('t', 'true_x', 'true_y', 'true_yaw')
        samples = {key: np.array([float(row[key]) for row in records]) for key in keys}
        if len(records) < 2 or np.any(np.diff(samples['t']) <= 0):
            raise SystemExit(f'Invalid trajectory samples: {path}')
        step = float(np.max(np.diff(samples['t'])))
        maze = path.name[4]
        suffix = '_dim' if '_dim_' in path.name else ''
        gap = clearance(samples, package / f'worlds/maze_{maze}{suffix}.sdf', collision)
        # Hull boundary speed bound at the benchmark's linear and yaw limits.
        # Each point in an interval is at most half an interval from a sample.
        conservative = gap - 1.3 * step / 2
        print(f'{path.stem},{gap:.3f},{step:.3f},{conservative:.3f}')


if __name__ == '__main__':
    main()
