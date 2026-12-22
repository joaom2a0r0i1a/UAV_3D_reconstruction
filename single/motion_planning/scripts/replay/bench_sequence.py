#!/usr/bin/env python3
"""Turn one behaviour replay into a KinoBench replay file: its sent references, moved into the bench box.

Usage: bench_sequence.py RUN_DIR CAPTURE OUT    (RUN_DIR holds the log.txt and sends.txt of CAPTURE's replay)
The first reference is the one in flight at the capture, with its recorded root; it gets a straight run-up from rest along its first velocity. OUT has one line per send:
send_offset t0_offset root_index dt n x y z heading ..., offsets in seconds from the first send.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge  # noqa: E402
import run_cases  # noqa: E402

BOX_CENTRE = np.array([-33.5, 0.0])
MIN_Z = 6.0
RUN_UP_ACCEL = 0.5


def run_up(points, dt):
    velocity = (points[1, :3] - points[0, :3]) / dt
    speed = float(np.linalg.norm(velocity))
    steps = int(np.ceil(speed / RUN_UP_ACCEL / dt))
    if steps == 0:
        return np.zeros((0, 4))
    left = np.arange(steps, 0, -1) * dt
    distance = speed * left - 0.5 * speed / (steps * dt) * left ** 2
    lead = np.repeat(points[:1], steps, axis=0)
    lead[:, :3] -= np.outer(distance, velocity / speed)
    return lead


def main():
    if len(sys.argv) != 4:
        print(__doc__)
        sys.exit(2)
    run_dir, capture, out = sys.argv[1:]
    refs = [r for r in judge.read_references(os.path.join(run_dir, "sends.txt")) if len(r["points"])]
    roots = judge.root_times(os.path.join(run_dir, "log.txt"), refs)
    first = refs[0]
    unflown = first["points"][max(0, int(round((first["switch"] - first["t0"]) / first["dt"]))):]
    lead = run_up(unflown, first["dt"])
    start = first["switch"] - len(lead) * first["dt"]
    refs[0] = dict(first, points=np.vstack([lead, unflown]), t0=start, switch=start)
    to_root = run_cases.time_to_root(capture)
    roots.insert(0, start + (len(refs[0]["points"]) - 1) * first["dt"] if to_root is None else first["switch"] + to_root)
    root_index = [int(round((root - r["t0"]) / r["dt"])) for root, r in zip(roots, refs)]
    every = np.vstack([r["points"][:, :3] for r in refs])
    shift = np.zeros(4)
    shift[:2] = BOX_CENTRE - (every.min(0) + every.max(0))[:2] / 2
    shift[2] = max(0.0, MIN_Z - every[:, 2].min())
    shift[3] = -2.0 * np.pi * np.round(refs[0]["points"][0, 3] / (2.0 * np.pi))
    with open(out, "w") as f:
        for ref, index in zip(refs, root_index):
            index = min(max(index, 0), len(ref["points"]) - 1)
            points = " ".join(f"{v:.6f}" for v in (ref["points"] + shift).ravel())
            f.write(f"{ref['switch'] - start:.6f} {ref['t0'] - start:.6f} {index} {ref['dt']:.6f} {len(ref['points'])} {points}\n")
    print(f"{out}: {len(refs)} references over {refs[-1]['switch'] - start:.1f} s, box {np.round(every.min(0) + shift[:3], 1)} to {np.round(every.max(0) + shift[:3], 1)}")


if __name__ == "__main__":
    main()
