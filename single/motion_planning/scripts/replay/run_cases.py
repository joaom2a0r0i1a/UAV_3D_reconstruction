#!/usr/bin/env python3
"""Run the behaviour replay cases of CASES/cases.tsv through a build's replay binaries, across each capture's sweep.

Usage (in the container): run_cases.py head|flagged CASE|all [--repeat N] [--time SEC] [--cases DIR]
       run_cases.py list [--cases DIR]       run_cases.py one BINDIR PLANNER CAPTURE CASE SCALE DELAY
head: today's planners plus cpp/seams.patch, as built by cpp/build.sh; exit 0 when no point of any capture shows its case's bug, 1 otherwise.
flagged: each capture's flagged build; exit 1 (RED) when every capture shows its bug at one or more points,
2 when a capture shows it at none. A replay that crashes, or a slow or unstable suite, gives exit 2 or 1 as printed.
cases.tsv columns: case, planner (KAEP | KRH_NBVP), flagged build (CASES/bin/<build>), capture folder under CASES, thresholds.
"""
import argparse
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import rosgraph
import rosparam
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import judge  # noqa: E402

WS = "/home/ros1/ros1_motion_ws"
HEAD_BIN = os.environ.get("REPLAY_BUILD", os.path.join(WS, "replay_cases/build"))
BUILD_SCRIPT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cpp/build.sh")
HEAD_CONFIG = os.path.join(WS, "src/UAV_3D_reconstruction/single/motion_planning/config")
GAIN_CONFIG = os.path.join(WS, "src/UAV_3D_reconstruction/core/gain_evaluation/config/GainConfig.yaml")
DEFAULT_CASES = os.path.join(WS, "replay_cases")
SCALES = (0.25, 0.5, 1.0, 1.5, 2.0, 3.0)
THRESHOLD_MARGIN_S = 0.1
TIME_THRESHOLDS_S = {"lead": 1.84, "boxed": 4.0, "recovery": 12.0}
MIN_SIM_S = 300.0
MIN_CAPTURES = 3
REPLAY_TIMEOUT_S = 120
MASTER_START_S = 15
WORKERS = os.cpu_count()
UPLOAD_LOCK = threading.Lock()


def start_master():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    os.environ["ROS_MASTER_URI"] = f"http://127.0.0.1:{port}"
    master = subprocess.Popen(["rosmaster", "--core", "-p", str(port)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    deadline = time.time() + MASTER_START_S
    while time.time() < deadline and master.poll() is None:
        if rosgraph.is_master_online(os.environ["ROS_MASTER_URI"]):
            return master
        time.sleep(0.1)
    master.kill()
    print("NOT RUN: the replay ROS master did not start")
    sys.exit(2)


def read_cases(cases_dir):
    rows = []
    with open(os.path.join(cases_dir, "cases.tsv")) as f:
        for line in f:
            if not line.strip() or line.startswith("#"):
                continue
            case, planner, build, capture, thresholds = line.rstrip("\n").split("\t")
            rows.append({"case": case, "planner": planner, "build": build,
                         "capture": os.path.join(cases_dir, capture), "thresholds": [t for t in thresholds.split(",") if t]})
    return rows


def slots(capture):
    return sorted(os.path.join(capture, d) for d in os.listdir(capture) if d.startswith("slot_"))


def plan_durations(capture):
    durations = []
    for slot in slots(capture):
        last_poll = None
        with open(os.path.join(slot, "tape.txt")) as tape:
            for line in tape:
                if line.startswith("poll "):
                    last_poll = line
        durations.append(float(last_poll.split()[1]) if last_poll else 0.0)
    return durations


def first_sim(capture):
    meta = open(os.path.join(slots(capture)[0], "meta.txt")).read().split()
    return float(meta[3])


def timeline(capture):
    names = ("t0", "dt", "root_index", "holding_end", "sent_length", "sent_index", "sent_at")
    with open(os.path.join(slots(capture)[0], "state.txt")) as state:
        fields = next(line.split()[1:] for line in state if line.startswith("timeline "))
    return dict(zip(names, map(float, fields)))


def time_to_root(capture):
    sent = timeline(capture)
    return sent["t0"] + sent["root_index"] * sent["dt"] - first_sim(capture) if sent["root_index"] >= 0 else None


def first_root(capture):
    return first_sim(capture) + (time_to_root(capture) or 0.0)


def sweep(row):
    longest = max(plan_durations(row["capture"]) + [1e-3])
    since_send = max(0.0, first_sim(row["capture"]) - timeline(row["capture"])["sent_at"])
    points = [(s, max(0.0, s - 1.0) * since_send) for s in SCALES]
    for name in row["thresholds"]:
        if name in TIME_THRESHOLDS_S:
            for sign in (-1, 1):
                points.append(((TIME_THRESHOLDS_S[name] + sign * THRESHOLD_MARGIN_S) / longest, 0.0))
        elif name == "root":
            to_root = time_to_root(row["capture"])
            if to_root is not None:
                for sign in (-1, 1):
                    points.append((1.0, max(0.0, to_root + sign * THRESHOLD_MARGIN_S)))
    return points


def bin_dir(cases_dir, mode, row):
    return HEAD_BIN if mode == "head" else os.path.join(cases_dir, "bin", row["build"])


def config_dir(cases_dir, mode, row):
    return HEAD_CONFIG if mode == "head" else os.path.join(cases_dir, "bin", row["build"], "config")


def merge(into, params):
    for key, value in params.items():
        if isinstance(value, dict) and isinstance(into.get(key), dict):
            merge(into[key], value)
        else:
            into[key] = value


def upload_params(ns, capture, cfg_dir, planner):
    merged = {}
    for path in (os.path.join(capture, "..", "params.yaml"), GAIN_CONFIG, os.path.join(cfg_dir, planner + ".yaml")):
        with open(path) as f:
            merge(merged, yaml.safe_load(f))
    merged["replay"]["capture"] = False
    with UPLOAD_LOCK:
        rosparam.upload_params(ns, merged)
        if rosparam.get_param(ns + "/replay/capture") is not False:
            raise RuntimeError(f"replay parameters of {ns} did not arrive")


def replay(binary, ns, capture, scale, delay, workdir):
    log = os.path.join(workdir, "log.txt")
    sends = os.path.join(workdir, "sends.txt")
    env = dict(os.environ, ROS_NAMESPACE=os.path.dirname(ns), ROSCONSOLE_FORMAT="${time} ${message}",
               ROSCONSOLE_STDOUT_LINE_BUFFERED="1", GLOG_minloglevel="1")
    lib = os.path.join(os.path.dirname(binary), "lib")
    if os.path.isdir(lib):
        env["LD_LIBRARY_PATH"] = lib + ":" + env.get("LD_LIBRARY_PATH", "")
    command = [binary, "--capture", capture, "--out", sends, "--scale", repr(scale), "--delay", repr(delay)]
    with open(log, "w") as out:
        try:
            rc = subprocess.run(command, stdout=out, stderr=subprocess.STDOUT, env=env, timeout=REPLAY_TIMEOUT_S).returncode
        except subprocess.TimeoutExpired:
            rc = "timeout"
    ended = os.path.exists(sends) and any(line.startswith(("end ", "stopped ")) for line in open(sends))
    return rc, ended, log, sends


def run_row(index, row, mode, cases_dir, keep, points):
    binary = os.path.join(bin_dir(cases_dir, mode, row), row["planner"] + "_replay")

    def point(numbered):
        number, (scale, delay) = numbered
        ns = f"/replay{index}_{number}/planner_node"
        upload_params(ns, row["capture"], config_dir(cases_dir, mode, row), row["planner"])
        workdir = tempfile.mkdtemp(prefix=f"replay{index}_", dir=keep)
        rc, ended, log, sends = replay(binary, ns, row["capture"], scale, delay, workdir)
        if rc != 0 or not ended:
            return scale, delay, None, f"replay exit {rc}, ended {ended}, log {log}"
        count, detail = judge.judge(row["case"], log, sends, first_root(row["capture"]))
        return scale, delay, count, detail

    results = list(points.map(point, enumerate(sweep(row))))
    return row, results


def report(done, cases_dir):
    lines = []
    verdict = {"bug_rows": 0, "clean_rows": 0, "broken": 0}
    for row, results in done:
        bugs = [r for r in results if r[2]]
        broken = [r for r in results if r[2] is None]
        verdict["broken"] += len(broken)
        verdict["bug_rows" if bugs else "clean_rows"] += 1
        name = f"{row['case']} {row['planner']} {os.path.relpath(row['capture'], cases_dir)}"
        row_lines = [f"{name} scale {scale:.3f} delay {delay:.2f}: {'BROKEN ' + detail if count is None else ('BUG ' + str(count) if count else 'clean')}"
                     for scale, delay, count, detail in results]
        row_lines.append(f"{name}: {len(bugs)} of {len(results)} points show the bug, {len(broken)} broken")
        print("\n".join(row_lines), flush=True)
        lines += row_lines + [detail for _, _, _, detail in results]
    return lines, verdict


def run():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["head", "flagged", "list", "one"])
    parser.add_argument("rest", nargs="*")
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--time", type=float, default=0.0)
    parser.add_argument("--cases", default=DEFAULT_CASES)
    args = parser.parse_args()
    rows = read_cases(args.cases)

    if args.mode == "list":
        bad = 0
        for case in sorted({r["case"] for r in rows}):
            for planner in sorted({r["planner"] for r in rows if r["case"] == case}):
                caps = [r for r in rows if r["case"] == case and r["planner"] == planner]
                sims = [first_sim(r["capture"]) - float(open(os.path.join(os.path.dirname(r["capture"]), "first_sim.txt")).read()) for r in caps]
                ok = len(caps) >= MIN_CAPTURES and all(s >= MIN_SIM_S for s in sims)
                bad += not ok
                print(f"{'OK  ' if ok else 'FAIL'} {case} {planner}: {len(caps)} captures, sim {', '.join(f'{s:.0f}' for s in sims)} s, builds {', '.join(sorted({r['build'] for r in caps}))}")
        print("run_cases list: " + ("FAIL" if bad else "PASS"))
        sys.exit(1 if bad else 0)

    if args.mode == "head" and subprocess.run(["bash", BUILD_SCRIPT], env=dict(os.environ, REPLAY_BUILD=HEAD_BIN)).returncode != 0:
        sys.exit(2)

    signal.signal(signal.SIGTERM, lambda *_: sys.exit(2))
    master = start_master()
    try:
        return replay_mode(args, rows)
    finally:
        master.terminate()
        master.wait()


def replay_mode(args, rows):
    if args.mode == "one":
        bindir, planner, capture, case, scale, delay = args.rest
        row = {"case": case, "planner": planner, "build": "", "capture": capture, "thresholds": []}
        ns = "/replay_one/planner_node"
        upload_params(ns, capture, HEAD_CONFIG if bindir == HEAD_BIN else os.path.join(bindir, "config"), planner)
        workdir = tempfile.mkdtemp(prefix="replay_one_")
        rc, ended, log, sends = replay(os.path.join(bindir, planner + "_replay"), ns, capture, float(scale), float(delay), workdir)
        count, detail = judge.judge(case, log, sends, first_root(capture)) if ended else (None, "no end")
        print(f"exit {rc} ended {ended} log {log}\n{detail}\nbug count {count}")
        sys.exit(0)

    selected = [r for r in rows if args.rest in ([], ["all"]) or r["case"] in args.rest]
    if not selected:
        print("NOT RUN: no case rows selected")
        sys.exit(2)
    keep = tempfile.mkdtemp(prefix="replay_runs_")
    outputs = []
    start = time.time()
    for repeat in range(args.repeat):
        with ThreadPoolExecutor(max_workers=WORKERS) as points, ThreadPoolExecutor(max_workers=len(selected)) as pool:
            done = pool.map(lambda ir: run_row(ir[0] + 1000 * repeat, ir[1], args.mode, args.cases, keep, points), enumerate(selected))
            lines, verdict = report(done, args.cases)
        outputs.append(lines)
    elapsed = time.time() - start
    print(f"replays done in {elapsed:.1f} s; runs kept in {keep}")
    if args.repeat > 1:
        same = all(o == outputs[0] for o in outputs)
        print("repeat: " + ("identical" if same else "DIFFERENT") + f" over {args.repeat} runs")
        if not same:
            sys.exit(1)
    if args.time and elapsed > args.time:
        print(f"FAIL: suite took {elapsed:.1f} s, limit {args.time:.0f} s")
        sys.exit(1)
    shutil.rmtree(keep) if verdict["broken"] == 0 and args.mode == "head" and verdict["bug_rows"] == 0 else None
    if verdict["broken"]:
        print(f"NOT RUN: {verdict['broken']} replays broke")
        sys.exit(2)
    if args.mode == "head":
        print("run_cases head: " + ("FAIL" if verdict["bug_rows"] else "PASS"))
        sys.exit(1 if verdict["bug_rows"] else 0)
    if verdict["clean_rows"]:
        print(f"run_cases flagged: {verdict['clean_rows']} captures show no bug at any point: broken case")
        sys.exit(2)
    print("run_cases flagged: FAIL (every capture shows its bug on its flagged build)")
    sys.exit(1)


if __name__ == "__main__":
    run()
