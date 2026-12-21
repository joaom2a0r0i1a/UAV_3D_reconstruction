#!/usr/bin/env python3
# Path length and velocity up to the 95% milestone
# Usage: MP=<motion_planning> [MODE=volume|gt] [BOX=4000] [FRAC=0.95] [UNOBS_PCT=0.0] path_vel_at95.py <label> [<label> ...]
# MODE=volume thresholds the Volume column against FRAC*BOX; MODE=gt thresholds known = 1 - UnknownVoxels,
# compensated by UNOBS_PCT as eval_plotting_node.py:409-412 does, against FRAC
import os, glob, math, re, datetime, sys
import rosbag

# yapf: disable
DATA = os.path.join(os.environ['MP'], 'data')
BOX  = float(os.environ.get('BOX', '4000'))
FRAC = float(os.environ.get('FRAC', '0.95'))
MODE = os.environ.get('MODE', 'volume')
UNOBS = float(os.environ.get('UNOBS_PCT', '0.0'))
TOPIC = '/uav1/estimation_manager/uav_state'
DT = 0.2
MATCH_S = 180.0
EVAL_COLUMNS = 10
# yapf: enable


def evaluated(csv):
    if not os.path.isfile(csv):
        return False
    with open(csv) as f:
        return len(f.readline().split(',')) >= EVAL_COLUMNS


def t95_of(csv):
    thr = FRAC if MODE == 'gt' else FRAC * BOX
    with open(csv) as f:
        rows = [r.strip().split(',') for r in f if r.strip()]
    data = [(float(r[1]), 1.0 - max((float(r[7]) - UNOBS) / (1.0 - UNOBS), 0.0) if MODE == 'gt' else float(r[9]))
            for r in rows[2:] if len(r) >= EVAL_COLUMNS and r[1].replace('.', '', 1).isdigit()]
    for i, (t, v) in enumerate(data):
        if v >= thr:
            if i == 0:
                return t
            t0, v0 = data[i - 1]
            return t if v == v0 else t0 + (thr - v0) * (t - t0) / (v - v0)
    return None


def ds_until(path, t95):
    ds = 0.0
    dx = dy = dz = tlk = t0 = None
    with rosbag.Bag(path) as bag:
        for _, msg, _ in bag.read_messages(topics=[TOPIC]):
            t = msg.header.stamp.to_sec()
            x, y, z = msg.pose.position.x, msg.pose.position.y, msg.pose.position.z
            if t0 is None:
                t0 = t
            if (t - t0) > t95:
                break
            if tlk is None:
                dx, dy, dz, tlk = x, y, z, t
            elif t - tlk >= DT:
                ds += math.sqrt((x - dx)**2 + (y - dy)**2 + (z - dz)**2)
                dx, dy, dz, tlk = x, y, z, t
    return ds


def rdep(n):
    return datetime.datetime.strptime(n, '%Y%m%d_%H%M%S').timestamp()


def bdep(fn):
    m = re.search(r'(\d{4})-(\d{2})-(\d{2})-(\d{2})-(\d{2})-(\d{2})', fn)
    return datetime.datetime(*map(int, m.groups())).timestamp() if m else None


def stats(v):
    n = len(v)
    if n == 0:
        return (0, float('nan'), float('nan'))
    m = sum(v) / n
    return (n, m, math.sqrt(sum((x - m)**2 for x in v) / n))


def label_runs(ld):
    return sorted(d for d in glob.glob(ld + '/2026*') if os.path.isdir(d))


def print_label_header(L):
    print('=' * 74)
    print(f'### {L}   ({FRAC * 100:.0f}% known, GT mode)' if MODE == 'gt' else f'### {L}   ({FRAC * 100:.0f}% of {BOX:.0f} m^3 box)')


if __name__ == '__main__':
    for L in sys.argv[1:]:
        ld = os.path.join(DATA, L)
        runs = label_runs(ld)
        bags = sorted(glob.glob(ld + '/tmp_bags/*.bag'))
        used = set()
        paths = []
        vels = []
        t95s = []
        print_label_header(L)
        for r in runs:
            csv = os.path.join(r, 'voxblox_data.csv')
            if not evaluated(csv):
                print(f'  {os.path.basename(r)}: evaluation not run')
                continue
            t95 = t95_of(csv)
            if t95 is None:
                print(f'  {os.path.basename(r)}: never reached {FRAC * 100:.0f}%')
                continue
            rt = rdep(os.path.basename(r))
            best = None
            bd = 1e18
            for b in bags:
                be = bdep(os.path.basename(b))
                if be is None or b in used:
                    continue
                d = abs(be - rt)
                if d < bd:
                    bd = d
                    best = b
            if best is None or bd > MATCH_S:
                print(f'  {os.path.basename(r)}: t95={t95/60:.2f}min  NO bag -> excluded')
                continue
            used.add(best)
            ds = ds_until(best, t95)
            v = ds / t95 if t95 > 0 else 0.0
            paths.append(ds)
            vels.append(v)
            t95s.append(t95 / 60.0)
            print(
                f'  {os.path.basename(r)}: t95={t95/60:6.2f}min  path@95={ds:7.1f}m  vel@95={v:.3f}m/s')
        n, pm, ps = stats(paths)
        _, vm, vs = stats(vels)
        _, tm, ts = stats(t95s)
        print(
            f'  -> N={n}  t95={tm:.2f}+/-{ts:.2f}min  path@95={pm:.1f}+/-{ps:.1f}m  vel@95={vm:.3f}+/-{vs:.3f}m/s'
        )
