#!/usr/bin/env python3
"""Judge one behaviour replay: does the planner show a case's bug?

Usage: judge.py CASE LOG SENDS FIRST_ROOT    (CASE: lgl | drop | bnf | bwf | skip)
LOG is the replay's console output (ROSCONSOLE_FORMAT '${time} ${message}'), SENDS the driver's
reference file, FIRST_ROOT the sim time of the root in flight at the capture. Prints the events it read and 'BUG <case> <count>' or 'CLEAN <case>'; exit 1 on a bug.
"""
import math
import re
import sys

import numpy as np

REPLAN_LEAD_S = 1.84
STOPPED_MPS = 0.1
CHAIN_LEAD_S = 4.5
FLOWN_DT_S = 0.05
SWITCH_WINDOW_S = 0.2
SWITCH_TOL_M = 0.1

COLOUR = re.compile(r"\x1b\[[0-9;]*m")
SENT_ROOT = re.compile(r"Sent root at planned time (\d+\.\d+)")
LINE = re.compile(r"^\d+\.\d+, (\d+\.\d+) \[(?:KAEP|KRH_NBVP)\]: (.*)$")
BACKTRACKS = ("backtrack", "moving_root_backtrack", "global_backtrack")
EVENTS = [
    ("global", re.compile(r"^Start Expanding Global")),
    ("local", re.compile(r"^Start Expanding Local")),
    ("dropped", re.compile(r"^Plan finished")),
    ("root_at_reference_end", re.compile(r"^(?:.*; )?Global tree root moved along the sent reference from \S+ s to -")),
    ("root_moved", re.compile(r"^(?:.*; )?Global tree root moved")),
    ("sent", re.compile(r"^Sent root")),
    ("global_backtrack", re.compile(r"^Global Backtracking \(")),
    ("moving_root_backtrack", re.compile(r"^Backtracking \(.*root speed (?!0\.00 )")),
    ("backtrack", re.compile(r"^Backtracking \(")),
    ("rotation", re.compile(r"^Backtrack Rotation")),
]


def read_events(path):
    events = []
    planner_lines = 0
    with open(path, errors="replace") as log:
        for line in log:
            m = LINE.match(COLOUR.sub("", line).strip())
            if not m:
                continue
            planner_lines += 1
            for name, pattern in EVENTS:
                if pattern.match(m.group(2)):
                    events.append((float(m.group(1)), name))
                    break
    return events, planner_lines


def read_references(path):
    refs = []
    with open(path) as f:
        for line in f:
            parts = line.split()
            if not parts or parts[0] not in ("initial", "send"):
                continue
            switch, t0, dt, n = float(parts[1]), float(parts[2]), float(parts[3]), int(parts[4])
            pts = np.array([float(v) for v in parts[5:5 + 4 * n]]).reshape(n, 4) if n else np.zeros((0, 4))
            refs.append({"kind": parts[0], "switch": switch, "t0": t0, "dt": dt, "points": pts})
    return refs


def ref_state(ref, t):
    pts = ref["points"]
    if len(pts) == 0:
        return None, 0.0
    s = max(0.0, (t - ref["t0"]) / ref["dt"])
    i = min(len(pts) - 1, int(math.floor(s)))
    if i >= len(pts) - 1:
        return pts[-1, :3], 0.0
    frac = s - i
    pos = pts[i, :3] + frac * (pts[i + 1, :3] - pts[i, :3])
    return pos, float(np.linalg.norm(pts[i + 1, :3] - pts[i, :3]) / ref["dt"])


def active_ref(refs, t):
    current = None
    for ref in refs:
        if ref["kind"] == "initial" or ref["switch"] <= t:
            current = ref
    return current


def lost_decisions(events):
    lost = 0
    in_global = pending = False
    for _, e in events:
        if e == "global":
            in_global, pending = True, False
        elif e == "local":
            lost += pending
            in_global = pending = False
        elif e == "dropped" and in_global:
            pending = True
        elif e == "sent":
            in_global = pending = False
    return lost


def drops_within_lead(events):
    count = 0
    start = None
    for t, e in events:
        if e == "global":
            start = t
        elif e == "dropped" and start is not None:
            count += (t - start) <= REPLAN_LEAD_S
            start = None
        elif e in ("sent", "local"):
            start = None
    return count


def backtracks_while_moving(events, refs):
    count = 0
    root_moves = global_from_moving_root = False
    for t, e in events:
        if e in BACKTRACKS:
            ref = active_ref(refs, t)
            _, speed = ref_state(ref, t) if ref else (None, 0.0)
            count += speed > STOPPED_MPS or e == "moving_root_backtrack" or (e == "global_backtrack" and global_from_moving_root)
        global_from_moving_root = e == "global" and root_moves
        root_moves = e in ("dropped", "root_moved")
    return count


def root_times(log_path, refs):
    with open(log_path, errors="replace") as log:
        logged = [float(m.group(1)) for m in map(SENT_ROOT.search, log) if m]
    path_ends = [ref["t0"] + (len(ref["points"]) - 1) * ref["dt"] for ref in refs[1:]]
    if not logged:
        return path_ends
    if len(logged) != len(refs) - 1:
        raise ValueError(f"unreadable replay: {len(logged)} logged roots for {len(refs) - 1} sends in {log_path}")
    return logged


def chained_replans(events, refs, log_path):
    count = 0
    previous_far = False
    for root, ref in zip(root_times(log_path, refs), refs[1:]):
        trees = [e for t, e in events if e in ("local", "global") and t <= ref["switch"]]
        far = trees[-1:] != ["global"] and root - ref["switch"] > CHAIN_LEAD_S
        count += far and previous_far
        previous_far = far
    return count


def skipped_switches(events, refs, log_path, first_root):
    count = 0
    old_roots = [first_root] + root_times(log_path, refs)
    for prev, ref, old_root in zip(refs, refs[1:], old_roots):
        if ref["kind"] != "send":
            continue
        ts = ref["switch"]
        if any(prev["switch"] <= t <= ts and e in BACKTRACKS + ("rotation",) for t, e in events):
            continue
        prev_end = prev["t0"] + (len(prev["points"]) - 1) * prev["dt"]
        worst = 0.0
        window = max(SWITCH_WINDOW_S, old_root - ts)
        for k in range(int(round(window / FLOWN_DT_S)) + 1):
            t = ts + k * FLOWN_DT_S
            if t > prev_end:
                break
            old, _ = ref_state(prev, t)
            new, _ = ref_state(ref, t)
            if old is not None and new is not None:
                worst = max(worst, float(np.linalg.norm(old - new)))
        count += worst > SWITCH_TOL_M
    return count


def judge(case, log_path, sends_path, first_root):
    events, planner_lines = read_events(log_path)
    refs = read_references(sends_path)
    if planner_lines == 0 or not refs:
        return None, f"unreadable replay: {planner_lines} planner lines, {len(refs)} references in {log_path}"
    rules = {
        "lgl": lambda: lost_decisions(events),
        "drop": lambda: drops_within_lead(events) + lost_decisions(events),
        "bwf": lambda: backtracks_while_moving(events, refs),
        "bnf": lambda: chained_replans(events, refs, log_path),
        "skip": lambda: skipped_switches(events, refs, log_path, first_root),
    }
    try:
        count = rules[case]()
    except ValueError as error:
        return None, str(error)
    summary = " ".join(f"{e}@{t - events[0][0]:.3f}" for t, e in events) if events else "no events"
    sends = sum(r["kind"] == "send" for r in refs)
    return count, f"events: {summary} | sends {sends}"


def main():
    if len(sys.argv) != 5:
        print(__doc__)
        sys.exit(2)
    count, detail = judge(*sys.argv[1:4], float(sys.argv[4]))
    print(detail)
    if count is None:
        sys.exit(2)
    print(f"BUG {sys.argv[1]} {count}" if count else f"CLEAN {sys.argv[1]}")
    sys.exit(1 if count else 0)


if __name__ == "__main__":
    main()
