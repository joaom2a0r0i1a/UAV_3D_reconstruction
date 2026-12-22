#!/usr/bin/env python3
"""Judge one behaviour replay: does the planner show a case's bug?

Usage: judge.py CASE LOG SENDS    (CASE: lgl | drop | bnf | bwf | skip)
LOG is the replay's console output (ROSCONSOLE_FORMAT '${time} ${message}'), SENDS the driver's
reference file. Prints the events it read and 'BUG <case> <count>' or 'CLEAN <case>'; exit 1 on a bug.
Rules: lgl C15, drop C18 within the replan lead, bwf C17 on any backtrack while the UAV moves,
bnf behaviour.py's turnaround on the flown path, skip C4(a) on the unflown old points of the first 0.2 s after a send.
"""
import math
import re
import sys

import numpy as np

REPLAN_LEAD_S = 1.84
STOPPED_MPS = 0.1
TURN_DEG = 135.0
ARC_STEP_M = 0.5
CHORD_STEPS = 2
FLOWN_DT_S = 0.05
SWITCH_WINDOW_S = 0.2
SWITCH_TOL_M = 0.1

COLOUR = re.compile(r"\x1b\[[0-9;]*m")
LINE = re.compile(r"^\d+\.\d+, (\d+\.\d+) \[(?:KAEP|KRH_NBVP)\]: (.*)$")
EVENTS = [
    ("global", re.compile(r"^Start Expanding Global")),
    ("local", re.compile(r"^Start Expanding Local")),
    ("dropped", re.compile(r"^Plan finished")),
    ("sent", re.compile(r"^Sent root")),
    ("global_backtrack", re.compile(r"^Global Backtracking \(")),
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


def flown(refs, t_begin, t_end):
    out = []
    t = t_begin
    while t <= t_end:
        ref = active_ref(refs, t)
        pos, _ = ref_state(ref, t) if ref else (None, 0.0)
        if pos is not None:
            out.append(pos)
        t += FLOWN_DT_S
    return np.array(out)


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
    for t, e in events:
        if e in ("backtrack", "global_backtrack"):
            ref = active_ref(refs, t)
            _, speed = ref_state(ref, t) if ref else (None, 0.0)
            count += speed > STOPPED_MPS
    return count


def turnarounds(refs, events, end):
    begin = events[0][0] if events else refs[0]["switch"]
    p = flown(refs, begin, end)
    if len(p) < 2:
        return 0
    arc = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p[:, :2], axis=0), axis=1))])
    grid = np.arange(0.0, arc[-1], ARC_STEP_M)
    if len(grid) < 2 * CHORD_STEPS + 2:
        return 0
    q = np.stack([np.interp(grid, arc, p[:, j]) for j in range(2)], axis=1)
    chord = q[CHORD_STEPS:] - q[:-CHORD_STEPS]
    a, b = chord[:-CHORD_STEPS], chord[CHORD_STEPS:]
    cos_turn = np.sum(a * b, 1) / np.maximum(np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1), 1e-9)
    return int(np.sum(np.diff((cos_turn < math.cos(math.radians(TURN_DEG))).astype(int)) == 1))


def skipped_switches(refs, events):
    count = 0
    for prev, ref in zip(refs, refs[1:]):
        if ref["kind"] != "send":
            continue
        ts = ref["switch"]
        if any(prev["switch"] <= t <= ts and e in ("backtrack", "global_backtrack", "rotation") for t, e in events):
            continue
        prev_end = prev["t0"] + (len(prev["points"]) - 1) * prev["dt"]
        worst = 0.0
        for k in range(int(round(SWITCH_WINDOW_S / FLOWN_DT_S)) + 1):
            t = ts + k * FLOWN_DT_S
            if t > prev_end:
                break
            old, _ = ref_state(prev, t)
            new, _ = ref_state(ref, t)
            if old is not None and new is not None:
                worst = max(worst, float(np.linalg.norm(old - new)))
        count += worst > SWITCH_TOL_M
    return count


def judge(case, log_path, sends_path):
    events, planner_lines = read_events(log_path)
    refs = read_references(sends_path)
    if planner_lines == 0 or not refs:
        return None, f"unreadable replay: {planner_lines} planner lines, {len(refs)} references in {log_path}"
    end = max([t for t, _ in events] + [r["switch"] for r in refs] + [0.0])
    rules = {
        "lgl": lambda: lost_decisions(events),
        "drop": lambda: drops_within_lead(events) + lost_decisions(events),
        "bwf": lambda: backtracks_while_moving(events, refs),
        "bnf": lambda: turnarounds(refs, events, end),
        "skip": lambda: skipped_switches(refs, events),
    }
    count = rules[case]()
    summary = " ".join(f"{e}@{t - events[0][0]:.3f}" for t, e in events) if events else "no events"
    sends = sum(r["kind"] == "send" for r in refs)
    return count, f"events: {summary} | sends {sends}"


def main():
    if len(sys.argv) != 4:
        print(__doc__)
        sys.exit(2)
    count, detail = judge(*sys.argv[1:])
    print(detail)
    if count is None:
        sys.exit(2)
    print(f"BUG {sys.argv[1]} {count}" if count else f"CLEAN {sys.argv[1]}")
    sys.exit(1 if count else 0)


if __name__ == "__main__":
    main()
