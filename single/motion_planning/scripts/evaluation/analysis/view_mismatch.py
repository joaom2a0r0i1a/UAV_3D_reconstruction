#!/usr/bin/env python3
"""View mismatch of the planned camera poses: the share of unknown voxels seen from only one of the planned and the flown pose.

Usage (in noetic_ws): view_mismatch.py RUN [MAP ...]   RUN: a run folder, data/<label>/YYYYMMDD_HHMMSS; default maps: MAP_DEFAULT
level: planned camera level at the planned heading; tilted: planned camera at the planned attitude.
"""
import csv
import glob
import os
import struct
import sys

import numpy as np
import yaml

from tracking_metrics import PlannedRun, every_path, flown_at

MAP_DEFAULT = ('00005', '00010')
VOXEL_M = 0.2
RANGE_M = 5.0
H_FOV_RAD = 1.51844
V_FOV_RAD = 1.01229
PITCH_RAD = np.radians(10.0)
WINDOW_S = 120.0
STEP_S = 1.0
MIN_VOXELS = 50
FLOOR_SHIFT_M = 0.02
UNKNOWN, FREE, OCCUPIED = 0, 1, 2
BOX_GLOB = '/home/ros1/ros1_motion_ws/src/**/uav_gazebo_environments/config/%s.yaml'


def varint(data, i):
    shift = value = 0
    while True:
        byte = data[i]
        i += 1
        value |= (byte & 127) << shift
        shift += 7
        if byte < 128:
            return value, i


def varints(raw):
    ends = np.nonzero(raw < 128)[0]
    starts = np.r_[0, ends[:-1] + 1]
    lengths = ends - starts
    values = np.zeros(len(ends), np.uint64)
    for k in range(5):
        has = lengths >= k
        values[has] |= (raw[starts[has] + k] & 127).astype(np.uint64) << np.uint64(7 * k)
    return values


def load_grid(path):
    with open(path, 'rb') as f:
        data = f.read()
    messages, i = varint(data, 0)
    size, i = varint(data, i)
    i += size
    side = 16
    blocks = []
    for _ in range(messages - 1):
        size, i = varint(data, i)
        end, j = i + size, i
        origin = [0.0, 0.0, 0.0]
        while j < end and data[j] not in (0x38, 0x3a):
            tag = data[j]
            j += 1
            if tag & 7 == 0:
                value, j = varint(data, j)
                side = value if tag >> 3 == 1 else side
            else:
                if tag >> 3 in (3, 4, 5):
                    origin[(tag >> 3) - 3] = struct.unpack('<d', data[j:j + 8])[0]
                j += 8
        if j < end:
            packed = data[j] == 0x3a
            raw = np.frombuffer(data, np.uint8, end - j, j)
            if packed:
                values = varints(raw[varint(raw.tobytes()[:11], 1)[1]:])
            else:
                values = varints(raw)[1::2]
            blocks.append((origin, values.astype(np.uint32).reshape(-1, 3)[:, :2].copy().view(np.float32)))
        i = end
    origins = np.array([b[0] for b in blocks])
    low = origins.min(0)
    index = np.rint((origins - low) / (side * VOXEL_M)).astype(int)
    grid = np.zeros((index.max(0) + 1) * side, np.uint8)
    for (_, voxels), c in zip(blocks, index):
        a = c * side
        status = np.where(voxels[:, 1] < 1e-6, UNKNOWN, np.where(voxels[:, 0] > VOXEL_M, FREE, OCCUPIED))
        grid[a[0]:a[0] + side, a[1]:a[1] + side, a[2]:a[2] + side] = status.astype(np.uint8).reshape(side, side, side).transpose(2, 1, 0)
    return low, grid


def ray_directions():
    step = VOXEL_M / RANGE_M
    theta, phi = np.meshgrid(np.arange(-H_FOV_RAD / 2, H_FOV_RAD / 2, step),
                             np.arange(np.pi / 2 - V_FOV_RAD / 2, np.pi / 2 + V_FOV_RAD / 2, step) + PITCH_RAD, indexing='ij')
    return np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], -1).reshape(-1, 3)


class Viewer:
    def __init__(self, map_path, box):
        self.low, self.grid = load_grid(map_path)
        self.box_low = np.array([box['min_' + k] for k in 'xyz'])
        self.box_high = np.array([box['max_' + k] for k in 'xyz'])
        self.directions = ray_directions()
        self.ranges = np.arange(0.0, RANGE_M, VOXEL_M)

    def unknown_seen(self, position, rotation):
        x = position + self.ranges[None, :, None] * (self.directions @ rotation.T)[:, None, :]
        index = np.floor((x - self.low) / VOXEL_M).astype(int)
        inside = ((index >= 0) & (index < self.grid.shape)).all(-1)
        status = np.zeros(inside.shape, np.uint8)
        status[inside] = self.grid[index[inside][:, 0], index[inside][:, 1], index[inside][:, 2]]
        status[~((x >= self.box_low) & (x <= self.box_high)).all(-1)] = FREE
        seen = index[(np.cumsum(status == OCCUPIED, 1) == 0) & (status == UNKNOWN)] + 2000
        return np.unique(seen[:, 0] * 10 ** 8 + seen[:, 1] * 10 ** 4 + seen[:, 2])


def mismatch(a, b):
    both = len(np.intersect1d(a, b, assume_unique=True))
    either = len(a) + len(b) - both
    return 1.0 - both / either if either else 0.0


def heading_matrix(heading):
    c, s = np.cos(heading), np.sin(heading)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def attitude_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    path = sys.argv[1]
    run = PlannedRun(path)
    paths = every_path(run)
    if not paths:
        print('NOT RUN: no planned states in %s' % run.name)
        sys.exit(2)
    with open(os.path.join(path, 'rosparams.yaml')) as f:
        world = next(line.split(':')[1].strip() for line in f if line.strip().startswith('environment:'))
    with open(glob.glob(BOX_GLOB % world, recursive=True)[0]) as f:
        box = yaml.safe_load(f)['gain_box']
    with open(os.path.join(path, 'voxblox_data.csv')) as f:
        saved = {row['MapName']: row['RosTime'] for row in csv.DictReader(f)}
    stamps = np.concatenate([p['t'] for p in paths])
    states = {k: np.concatenate([p[k] for p in paths]) for k in ('pos', 'quat', 'heading')}
    rows = {'floor, 2 cm shift': [], 'level': [], 'tilted': []}
    for name in sys.argv[2:] or [m for m in MAP_DEFAULT if m in saved]:
        view = Viewer(os.path.join(path, 'voxblox_maps', name + '.vxblx'), box)
        t0 = float(saved[name])
        for t in np.arange(t0, t0 + WINDOW_S, STEP_S):
            k = int(np.argmin(np.abs(stamps - t)))
            if abs(stamps[k] - t) > STEP_S / 2 or stamps[k] > run.flown['t'][-1]:
                continue
            level = view.unknown_seen(states['pos'][k], heading_matrix(states['heading'][k]))
            if len(level) < MIN_VOXELS:
                continue
            flown = flown_at(run.flown, stamps[k:k + 1])
            seen = view.unknown_seen(flown['pos'][0], attitude_matrix(flown['quat'][0]))
            rows['floor, 2 cm shift'].append(mismatch(level, view.unknown_seen(states['pos'][k] + FLOOR_SHIFT_M / np.sqrt(3.0), heading_matrix(states['heading'][k]))))
            rows['level'].append(mismatch(level, seen))
            rows['tilted'].append(mismatch(view.unknown_seen(states['pos'][k], attitude_matrix(states['quat'][k])), seen))
    if not rows['level']:
        print('NOT RUN: no planned pose of %s sees %d unknown voxels' % (run.name, MIN_VOXELS))
        sys.exit(2)
    print('%s model=%s: %d poses' % (run.name, run.model, len(rows['level'])))
    for name, values in rows.items():
        print('  %-18s view mismatch median %.3f p95 %.3f' % (name, np.median(values), np.percentile(values, 95)))


if __name__ == '__main__':
    main()
