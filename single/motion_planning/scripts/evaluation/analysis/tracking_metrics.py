#!/usr/bin/env python3
"""Planned, commanded and flown tracking of the kinodynamic planners and the tracking bench, from a run's bag.

Usage (in noetic_ws, rosbag needed):
  tracking_metrics.py switches RUN [RUN ...]   the three replan-switch checks per run; exit 1 when one fails
  tracking_metrics.py report RUN [RUN ...]     the baseline report per run (markdown); exit 1 on an empty section
  tracking_metrics.py path RUN [RUN ...]       path error, flown against planned at each planned time, one PATH line per run and bench speed
  tracking_metrics.py against BASE BEST        exit 0 when BEST halves BASE's position and orientation path error
  tracking_metrics.py selftest [--nearest]     path error on known cases; --nearest forgives lag and fails
RUN is a run folder, data/<label>/YYYYMMDD_HHMMSS. Checks and sources: docs/system/planner-and-gain.md.
"""
import math
import os
import re
import sys

import numpy as np
import rosbag
from scipy.spatial import cKDTree

A_JUMP_M = 0.05
A_TIME_S = 0.1
A_DIST_M = 0.1
A_SLOW_MPS = 0.2
A_SAMPLE_S = 0.01
B_DROP_MPS = 0.1
B_LAG_S = 0.6
B_ANTICIPATION_S = 1.9
B_PLAN_SAMPLES = 26
C_HEADING_RAD = 0.2
C_MPC_OVERSHOOT = 0.01 * C_HEADING_RAD
C_STEP_S = 0.1
SWITCH_WINDOW_S = 1.0
GRAVITY = 9.81
PLAN_SAMPLE_S = 0.1
LIMITS = {
    'tilt_deg': 60.0,
    'accel_xy': 1.0,
    'accel_z': 1.0,
    'jerk': 20.0,
    'body_rate_deg': 60.0,
    'speed_xy': 1.0,
    'speed_z': 1.0,
    'heading_rate': 2.0,
    'heading_accel': 2.0,
}
LIMIT_EPS = 1e-6
LIMIT_STENCIL_SAMPLES = 3
JOIN_PROBE_S = 1e-6
UAV_RADIUS_M = 1.5
PLANNER_NODE = '/planner_node'
BAG_RE = re.compile(r'\[FLAG\] Rosbag: (\S+)')
REPLAN_RE = re.compile(r'Replan planning time ([0-9.]+) ms')
EDGE_RE = re.compile(r'Edge generation ([0-9.]+) us per state')
ROOT_RE = re.compile(r'Sent root at planned time ([0-9.]+)')
ROOT_MATCH_S = 0.5
SPEED_RE = re.compile(r'\[KinoBench\]: Speed (\w+) start')
ONE_SPEED = 'all'
MESH_CONV = 2.0 / 65535.0
MODEL_RE = re.compile(r'^\s*kino_model:\s*[\'"]?(\w+)', re.M)
ON_TIME_M = 0.10
ON_TIME_RAD = 0.10
HALF = 0.5
NEAREST_WINDOW_S = 0.5
SELFTEST_EPS = 1e-6


def bag_of(run):
    with open(os.path.join(run, 'data_log.txt')) as f:
        m = BAG_RE.search(f.read())
    if not m:
        sys.exit('%s: no Rosbag line in data_log.txt' % run)
    path = os.path.join(os.path.dirname(os.path.abspath(run)), 'tmp_bags', m.group(1) + '.bag')
    if not os.path.isfile(path):
        sys.exit('%s: no bag %s' % (run, path))
    return path


def topic_ending(bag, suffix):
    names = [t for t in bag.get_type_and_topic_info().topics if t.endswith(suffix)]
    return names[0] if names else None


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def tilt_of(q):
    r22 = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    return math.acos(max(-1.0, min(1.0, r22)))


def wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


class Run:
    def __init__(self, run):
        self.name = os.path.join(os.path.basename(os.path.dirname(os.path.abspath(run))), os.path.basename(os.path.abspath(run)))
        self.sent = []
        cmd, ref, state, edge, replan, roots = [], [], [], [], [], []
        blocks = {}
        with rosbag.Bag(bag_of(run)) as bag:
            t_sent = topic_ending(bag, '/sent_trajectory_out')
            t_cmd = topic_ending(bag, '/control_manager/tracker_cmd')
            t_ref = topic_ending(bag, '/mpc_tracker/current_trajectory_point')
            t_state = topic_ending(bag, '/estimation_manager/uav_state')
            t_mesh = topic_ending(bag, '/voxblox_node/mesh')
            topics = [t for t in (t_sent, t_cmd, t_ref, t_state, t_mesh, '/rosout') if t]
            for topic, msg, t in bag.read_messages(topics=topics):
                if topic == t_sent:
                    pts = np.array([[p.position.x, p.position.y, p.position.z, p.heading] for p in msg.points])
                    self.sent.append((t.to_sec(), msg.header.stamp.to_sec(), msg.dt, pts))
                elif topic == t_cmd:
                    cmd.append([msg.header.stamp.to_sec(), msg.position.x, msg.position.y, msg.position.z,
                                msg.velocity.x, msg.velocity.y, msg.velocity.z,
                                msg.acceleration.x, msg.acceleration.y, msg.acceleration.z, msg.heading])
                elif topic == t_ref:
                    p = msg.pose.position
                    if not ref or (p.x, p.y, p.z) != tuple(ref[-1][1:]):
                        ref.append([msg.header.stamp.to_sec(), p.x, p.y, p.z])
                elif topic == t_state:
                    p, v, q = msg.pose.position, msg.velocity.linear, msg.pose.orientation
                    state.append([msg.header.stamp.to_sec(), p.x, p.y, p.z, v.x, v.y, v.z, yaw_of(q), tilt_of(q)])
                elif topic == t_mesh:
                    for b in msg.mesh_blocks:
                        key = tuple(b.index)
                        if len(b.x) == 0:
                            blocks.pop(key, None)
                            continue
                        idx = np.array(b.index, dtype=float)
                        xyz = np.stack([np.asarray(b.x, float), np.asarray(b.y, float), np.asarray(b.z, float)], axis=1)
                        blocks[key] = (xyz * MESH_CONV + idx) * msg.block_edge_length
                elif topic == '/rosout' and msg.name.endswith(PLANNER_NODE):
                    m = EDGE_RE.search(msg.msg)
                    if m:
                        edge.append(float(m.group(1)))
                    m = REPLAN_RE.search(msg.msg)
                    if m:
                        replan.append(float(m.group(1)))
                    m = ROOT_RE.search(msg.msg)
                    if m:
                        roots.append((t.to_sec(), float(m.group(1))))
        self.cmd = np.array(cmd) if cmd else np.zeros((0, 11))
        self.roots = roots
        self.ref = np.array(ref) if ref else np.zeros((0, 4))
        self.state = np.array(state) if state else np.zeros((0, 9))
        self.edge_us = edge
        self.replan_ms = replan
        self.mesh = np.concatenate(list(blocks.values())) if blocks else np.zeros((0, 3))
        self.sent.sort(key=lambda s: s[0])
        if self.sent:
            last = self.sent[-1]
            self.t_begin = self.sent[0][0]
            self.t_end = max(last[0], last[1] + last[2] * (len(last[3]) - 1))
        else:
            self.t_begin = self.t_end = None

    def committed_until(self, k):
        pub = self.sent[k][0]
        near = [root for when, root in self.roots if abs(when - pub) <= ROOT_MATCH_S]
        return near[0] if near else np.inf

    def planned(self, times):
        out = np.full((len(times), 4), np.nan)
        switch_times = np.array([s[0] for s in self.sent])
        ks = np.searchsorted(switch_times, times, side='right') - 1
        for k in np.unique(ks):
            if k < 0:
                continue
            _, t0, dt, pts = self.sent[k]
            sel = ks == k
            f = np.clip((times[sel] - t0) / dt, 0.0, len(pts) - 1)
            heading = np.unwrap(pts[:, 3])
            for j in range(3):
                out[sel, j] = np.interp(f, np.arange(len(pts)), pts[:, j])
            out[sel, 3] = wrap(np.interp(f, np.arange(len(pts)), heading))
        return out

    def tracking(self, times):
        switch_times = np.array([s[0] for s in self.sent])
        ks = np.searchsorted(switch_times, times, side='right') - 1
        ends = np.array([s[1] + s[2] * (len(s[3]) - 1) for s in self.sent])
        return (ks >= 0) & (times <= ends[np.maximum(ks, 0)])

    def commanded(self, times):
        c = self.cmd
        out = np.empty((len(times), 7))
        for j in range(6):
            out[:, j] = np.interp(times, c[:, 0], c[:, 1 + j])
        out[:, 6] = wrap(np.interp(times, c[:, 0], np.unwrap(c[:, 10])))
        return out

    def reference(self, times):
        r = self.ref
        if len(r) < 2:
            return np.full((len(times), 3), np.nan)
        return np.stack([np.interp(times, r[:, 0], r[:, 1 + j]) for j in range(3)], axis=1)


def planned_speed(run, times):
    h = 0.5 * PLAN_SAMPLE_S
    a = run.planned(times - h)[:, :3]
    b = run.planned(times + h)[:, :3]
    return np.linalg.norm(b - a, axis=1) / (2.0 * h)


def switch_checks(run):
    res = {'switches': max(0, len(run.sent) - 1), 'jump': 0.0, 'old_points': 0, 'old_missed': 0,
           'worst_dist': 0.0, 'drop': 0.0, 'heading_step': 0.0}
    if res['switches'] == 0 or len(run.cmd) < 2:
        return res
    c = run.cmd
    for k in range(1, len(run.sent)):
        s = run.sent[k][0]
        w = (c[:, 0] >= s - SWITCH_WINDOW_S) & (c[:, 0] <= s + SWITCH_WINDOW_S)
        cw = c[w]
        if len(cw) >= 2:
            res['jump'] = max(res['jump'], float(np.max(np.linalg.norm(np.diff(cw[:, 1:4], axis=0), axis=1))))
        _, t0, dt, pts = run.sent[k - 1]
        tau = t0 + dt * np.arange(len(pts))
        recorded_until = run.ref[-1, 0] - A_TIME_S if len(run.ref) else np.inf
        committed = run.committed_until(k - 1) + 1e-6
        for i in np.nonzero((tau >= s) & (tau <= recorded_until) & (tau <= committed))[0]:
            res['old_points'] += 1
            speed = planned_speed(run, np.array([tau[i]]))[0]
            ts = np.arange(tau[i] - A_TIME_S, tau[i] + A_TIME_S + 1e-9, A_SAMPLE_S) if speed >= A_SLOW_MPS else np.array([tau[i]])
            dist = float(np.min(np.linalg.norm(run.reference(ts) - pts[i, :3], axis=1)))
            res['worst_dist'] = max(res['worst_dist'], dist)
            if not dist <= A_DIST_M:
                res['old_missed'] += 1
        tw = cw[:, 0]
        if len(tw):
            offsets = np.linspace(-B_LAG_S, B_ANTICIPATION_S, B_PLAN_SAMPLES)
            v_plan = np.min(np.stack([planned_speed(run, tw + o) for o in offsets]), axis=0)
            v_cmd = np.linalg.norm(cw[:, 4:7], axis=1)
            res['drop'] = max(res['drop'], float(np.nanmax(v_plan - v_cmd)))
        ts = np.arange(s - SWITCH_WINDOW_S, s + SWITCH_WINDOW_S - C_STEP_S + 1e-9, 0.01)
        h0 = run.commanded(ts)[:, 6]
        h1 = run.commanded(ts + C_STEP_S)[:, 6]
        res['heading_step'] = max(res['heading_step'], float(np.max(np.abs(wrap(h1 - h0)))))
    return res


def switch_verdicts(res):
    a = res['switches'] > 0 and res['jump'] <= A_JUMP_M and res['old_missed'] == 0
    b = res['switches'] > 0 and res['drop'] <= B_DROP_MPS
    c = res['switches'] > 0 and res['heading_step'] <= C_HEADING_RAD + C_MPC_OVERSHOOT
    return a, b, c


def switch_lines(run, res):
    a, b, c = switch_verdicts(res)
    word = lambda ok: 'PASS' if ok else 'FAIL'
    return [
        '%s: %d switches' % (run.name, res['switches']),
        '  a %s: max commanded jump %.3f m (limit %.2f); old unflown points missed %d of %d (worst %.3f m from the tracker reference within %.1f s of the planned time; limit %.1f m)%s'
        % (word(a), res['jump'], A_JUMP_M, res['old_missed'], res['old_points'], res['worst_dist'], A_TIME_S, A_DIST_M,
           '' if len(run.ref) >= 2 else '; no tracker reference in the bag'),
        '  b %s: worst commanded speed drop below the plan %.3f m/s (limit %.1f)' % (word(b), res['drop'], B_DROP_MPS),
        '  c %s: worst commanded heading change %.4f rad per %.1f s (limit %.1f + MPC overshoot %.3f)' % (word(c), res['heading_step'], C_STEP_S, C_HEADING_RAD, C_MPC_OVERSHOOT),
    ]


def rmse_p95(e):
    e = e[~np.isnan(e)]
    if len(e) == 0:
        return None
    return float(np.sqrt(np.mean(e ** 2))), float(np.percentile(e, 95))


def fmt(v, unit):
    return 'n/a' if v is None else '%.3f / %.3f %s' % (v[0], v[1], unit)


def tilt_from_accel(a):
    return np.arctan2(np.linalg.norm(a[:, :2], axis=1), GRAVITY + a[:, 2])


def plan_joins(run):
    joins = []
    for k in range(1, len(run.sent)):
        s = run.sent[k][0]
        jump = float(np.linalg.norm(run.planned(np.array([s]))[0, :3] - run.planned(np.array([s - JOIN_PROBE_S]))[0, :3]))
        if jump > A_JUMP_M:
            joins.append((s, jump))
    return joins


def near_join(joins, times):
    out = np.zeros(len(times), dtype=bool)
    for s, _ in joins:
        out |= np.abs(times - s) <= LIMIT_STENCIL_SAMPLES * PLAN_SAMPLE_S
    return out


def section_errors(run):
    st = run.state
    sel = (st[:, 0] >= run.t_begin) & (st[:, 0] <= run.t_end)
    in_run = int(sel.sum())
    sel[sel] = run.tracking(st[sel, 0])
    t = st[sel, 0]
    if len(t) < 3:
        return []
    plan = run.planned(t)
    cmd = run.commanded(t)
    h = PLAN_SAMPLE_S
    plan_acc = (run.planned(t + h)[:, :3] - 2.0 * plan[:, :3] + run.planned(t - h)[:, :3]) / (h * h)
    cmd_acc = np.stack([np.interp(t, run.cmd[:, 0], run.cmd[:, 7 + j]) for j in range(3)], axis=1)
    tilt_p, tilt_c, tilt_f = tilt_from_accel(plan_acc), tilt_from_accel(cmd_acc), st[sel, 8]
    pos = {'planned-commanded': np.linalg.norm(plan[:, :3] - cmd[:, :3], axis=1),
           'commanded-flown': np.linalg.norm(cmd[:, :3] - st[sel, 1:4], axis=1),
           'planned-flown': np.linalg.norm(plan[:, :3] - st[sel, 1:4], axis=1)}
    yaw = {'planned-commanded': np.abs(wrap(plan[:, 3] - cmd[:, 6])),
           'commanded-flown': np.abs(wrap(cmd[:, 6] - st[sel, 7])),
           'planned-flown': np.abs(wrap(plan[:, 3] - st[sel, 7]))}
    smooth = ~near_join(plan_joins(run), t)
    tilt = {'planned-commanded': np.degrees(np.abs(tilt_p - tilt_c))[smooth],
            'commanded-flown': np.degrees(np.abs(tilt_c - tilt_f)),
            'planned-flown': np.degrees(np.abs(tilt_p - tilt_f))[smooth]}
    lines = ['| pair | position RMSE / p95 | yaw RMSE / p95 | tilt RMSE / p95 |', '|---|---|---|---|']
    for k in pos:
        lines.append('| %s | %s | %s | %s |' % (k, fmt(rmse_p95(pos[k]), 'm'), fmt(rmse_p95(yaw[k]), 'rad'), fmt(rmse_p95(tilt[k]), 'deg')))
    lines.append('%d of %d flown samples from %.1f s to %.1f s, while a sent trajectory is active up to its last planned point; planned tilt (a second difference of the plan) leaves out %d more within %.1f s of a plan join' % (len(t), in_run, t[0] - run.t_begin, t[-1] - run.t_begin, int((~smooth).sum()), LIMIT_STENCIL_SAMPLES * PLAN_SAMPLE_S))
    return lines


def section_limits(run):
    t = np.arange(run.t_begin, run.t_end, PLAN_SAMPLE_S)
    if len(t) < 5:
        return []
    p = run.planned(t)
    dt = PLAN_SAMPLE_S
    joins = plan_joins(run)
    joined = ~near_join(joins, t)
    v = np.gradient(p[:, :3], dt, axis=0)
    a = np.gradient(v, dt, axis=0)
    j = np.gradient(a, dt, axis=0)
    heading = np.unwrap(p[:, 3])
    hr = np.gradient(heading, dt)
    ha = np.gradient(hr, dt)
    thrust = a + np.array([0.0, 0.0, GRAVITY])
    zb = thrust / np.linalg.norm(thrust, axis=1)[:, None]
    j_perp = j - np.sum(j * zb, axis=1)[:, None] * zb
    body_rate = np.degrees(np.linalg.norm(j_perp, axis=1) / np.linalg.norm(thrust, axis=1))
    values = {
        'tilt_deg': np.degrees(tilt_from_accel(a)),
        'accel_xy': np.linalg.norm(a[:, :2], axis=1),
        'accel_z': np.abs(a[:, 2]),
        'jerk': np.linalg.norm(j, axis=1),
        'body_rate_deg': body_rate,
        'speed_xy': np.linalg.norm(v[:, :2], axis=1),
        'speed_z': np.abs(v[:, 2]),
        'heading_rate': np.abs(hr),
        'heading_accel': np.abs(ha),
    }
    lines = ['| quantity | limit | share of planned states over | max |', '|---|---|---|---|']
    for k, x in values.items():
        x = x[joined]
        lines.append('| %s | %.1f | %.2f %% | %.3f |' % (k, LIMITS[k], 100.0 * np.mean(x > LIMITS[k] + LIMIT_EPS), float(np.max(x))))
    lines.append('%d planned states at %.1f s (%d left out within %.1f s of a plan join; plan joins, sends that start more than %.2f m from the plan before them: %d, largest jump %.2f m; a goto or retreat start or a skipped part of the plan, not a planned state); thrust is read as the vertical acceleration (MRS vertical limit), body rate as |jerk across the thrust axis| / |thrust|' % (int(joined.sum()), dt, int((~joined).sum()), LIMIT_STENCIL_SAMPLES * dt, A_JUMP_M, len(joins), max([jump for _, jump in joins], default=0.0)))
    return lines


def section_clearance(run):
    if len(run.mesh) == 0:
        return []
    tree = cKDTree(run.mesh)
    st = run.state
    sel = (st[:, 0] >= run.t_begin) & (st[:, 0] <= run.t_end)
    t = np.arange(run.t_begin, run.t_end, PLAN_SAMPLE_S)
    d_plan, _ = tree.query(run.planned(t)[:, :3])
    d_flown, _ = tree.query(st[sel, 1:4])
    lines = ['| path | min | p5 | mean | share under %.1f m |' % UAV_RADIUS_M, '|---|---|---|---|---|']
    for name, d in (('planned', d_plan), ('flown', d_flown)):
        lines.append('| %s | %.3f m | %.3f m | %.3f m | %.2f %% |' % (name, float(np.min(d)), float(np.percentile(d, 5)), float(np.mean(d)), 100.0 * np.mean(d < UAV_RADIUS_M)))
    lines.append('map: %d mesh vertices from the bag' % len(run.mesh))
    return lines


def section_timing(run):
    if not run.edge_us or not run.replan_ms:
        return []
    e, r = np.array(run.edge_us), np.array(run.replan_ms)
    return ['| quantity | n | mean | p95 | max |', '|---|---|---|---|---|',
            '| edge generation per state | %d | %.3f us | %.3f us | %.3f us |' % (len(e), e.mean(), np.percentile(e, 95), e.max()),
            '| planning time per replan | %d | %.1f ms | %.1f ms | %.1f ms |' % (len(r), r.mean(), np.percentile(r, 95), r.max())]


def report(runs):
    empty = []
    out = []
    for run in runs:
        out.append('## %s' % run.name)
        if not run.sent:
            out.append('no sent trajectories in the bag')
            empty.append('%s: every section' % run.name)
            continue
        res = switch_checks(run)
        sections = [
            ('1. Tracking error, planned against commanded against flown', section_errors(run)),
            ('2. Switch checks', switch_lines(run, res)[1:] if res['switches'] else []),
            ('3. Planned states over the limits', section_limits(run)),
            ('4. Clearance from the map, planned against flown', section_clearance(run)),
            ('5. Timing', section_timing(run)),
        ]
        for title, lines in sections:
            out.append('### ' + title)
            if not lines:
                out.append('EMPTY')
                empty.append('%s: %s' % (run.name, title))
            out.extend(lines)
        out.append('')
    print('\n'.join(out))
    if empty:
        print('FAIL: empty sections: ' + '; '.join(empty))
        return 1
    print('PASS: every section of %d runs holds values' % len(runs))
    return 0


def switches(runs):
    bad = []
    for run in runs:
        res = switch_checks(run)
        for line in switch_lines(run, res):
            print(line)
        if not all(switch_verdicts(res)):
            bad.append(run.name)
    if bad:
        print('FAIL: %s' % ', '.join(bad))
        return 1
    print('PASS: a, b and c hold at every switch of %d runs' % len(runs))
    return 0


def xyz(v):
    return [v.x, v.y, v.z]


class PlannedRun:
    def __init__(self, run):
        self.name = os.path.join(os.path.basename(os.path.dirname(os.path.abspath(run))), os.path.basename(os.path.abspath(run)))
        with open(os.path.join(run, 'rosparams.yaml')) as f:
            model = MODEL_RE.search(f.read())
        self.model = model.group(1) if model else 'none'
        self.paths = {}
        speed = ONE_SPEED
        flown = {k: [] for k in ('t', 'pos', 'quat', 'vel', 'acc')}
        with rosbag.Bag(bag_of(run)) as bag:
            t_plan = topic_ending(bag, '/planned_states_out')
            t_state = topic_ending(bag, '/estimation_manager/uav_state')
            for topic, msg, _ in bag.read_messages(topics=[t for t in (t_plan, t_state, '/rosout') if t]):
                if topic == '/rosout':
                    m = SPEED_RE.search(msg.msg)
                    speed = m.group(1) if m else speed
                elif topic == t_state:
                    flown['t'].append(msg.header.stamp.to_sec())
                    flown['pos'].append(xyz(msg.pose.position))
                    flown['quat'].append(xyz(msg.pose.orientation) + [msg.pose.orientation.w])
                    flown['vel'].append(xyz(msg.velocity.linear))
                    flown['acc'].append(xyz(msg.acceleration.linear))
                else:
                    self.paths.setdefault(speed, []).append({'t': np.array([s.to_sec() for s in msg.stamps]),
                                       'pos': np.array([xyz(p) for p in msg.position]),
                                       'quat': np.array([xyz(q) + [q.w] for q in msg.orientation]),
                                       'vel': np.array([xyz(v) for v in msg.velocity]),
                                       'acc': np.array([xyz(a) for a in msg.acceleration]),
                                       'heading': np.array(msg.heading)})
        self.flown = {k: np.array(v) for k, v in flown.items()}


def flown_at(flown, times):
    t = flown['t']
    k = np.clip(np.searchsorted(t, times), 1, len(t) - 1)
    f = np.clip((times - t[k - 1]) / (t[k] - t[k - 1]), 0.0, 1.0)[:, None]
    out = {name: (1 - f) * flown[name][k - 1] + f * flown[name][k] for name in ('pos', 'vel', 'acc')}
    a, b = flown['quat'][k - 1], flown['quat'][k]
    b = np.where(np.sum(a * b, axis=1, keepdims=True) < 0.0, -b, b)
    q = (1 - f) * a + f * b
    out['quat'] = q / np.linalg.norm(q, axis=1, keepdims=True)
    return out


def nearest_times(path, flown):
    times = []
    for t, p in zip(path['t'], path['pos']):
        near = np.nonzero(np.abs(flown['t'] - t) <= NEAREST_WINDOW_S)[0]
        times.append(flown['t'][near[np.argmin(np.linalg.norm(flown['pos'][near] - p, axis=1))]])
    return np.array(times)


def path_errors(path, flown, nearest=False):
    recorded = (path['t'] >= flown['t'][0]) & (path['t'] <= flown['t'][-1])
    if not recorded.any():
        return None
    path = {k: v[recorded] for k, v in path.items()}
    at = flown_at(flown, nearest_times(path, flown) if nearest else path['t'])
    dot = np.clip(np.abs(np.sum(path['quat'] * at['quat'], axis=1)), 0.0, 1.0)
    errors = {k: np.linalg.norm(path[k] - at[k], axis=1) for k in ('pos', 'vel', 'acc')}
    errors['ori'] = 2.0 * np.arccos(dot)
    errors['on_time'] = (errors['pos'] <= ON_TIME_M + LIMIT_EPS) & (errors['ori'] <= ON_TIME_RAD + LIMIT_EPS)
    errors['speed'] = np.linalg.norm(path['vel'], axis=1)
    return errors


def path_summary(paths, flown, nearest=False):
    errors = [e for e in (path_errors(p, flown, nearest) for p in paths) if e is not None]
    if not errors:
        return None
    out = {k: float(np.mean([np.sqrt(np.mean(e[k] ** 2)) for e in errors])) for k in ('pos', 'ori', 'vel', 'acc')}
    out['speed'] = float(np.mean(np.concatenate([e['speed'] for e in errors])))
    out['on_time'] = 100.0 * float(np.mean(np.concatenate([e['on_time'] for e in errors])))
    out['paths'] = len(errors)
    out['worst_pos'], out['worst_ori'] = (float(max(np.max(e[k]) for e in errors)) for k in ('pos', 'ori'))
    return out


def every_path(run):
    return [p for paths in run.paths.values() for p in paths]


def path_report(runs):
    missing = []
    for run in runs:
        summaries = {speed: path_summary(paths, run.flown) for speed, paths in run.paths.items()}
        if not any(summaries.values()):
            missing.append(run.name)
            continue
        for speed, s in summaries.items():
            print('%s %s: on-time share %.1f %% of planned points within %.2f m and %.2f rad' % (run.name, speed, s['on_time'], ON_TIME_M, ON_TIME_RAD))
            print('PATH model=%s limits=%s pos=%.4f ori=%.4f vel=%.4f acc=%.4f speed=%.4f paths=%d worst_pos=%.4f worst_ori=%.4f on_time=%.1f'
                  % (run.model, speed, s['pos'], s['ori'], s['vel'], s['acc'], s['speed'], s['paths'], s['worst_pos'], s['worst_ori'], s['on_time']))
    if missing:
        print('NOT RUN: no planned states in %s' % ', '.join(missing))
        return 2
    return 0


def against(base, best):
    a, b = path_summary(every_path(base), base.flown), path_summary(every_path(best), best.flown)
    if a is None or b is None:
        print('NOT RUN: no planned states in %s' % (base.name if a is None else best.name))
        return 2
    ratio = {k: b[k] / a[k] for k in ('pos', 'ori', 'vel', 'acc')}
    ok = ratio['pos'] <= HALF and ratio['ori'] <= HALF and ratio['vel'] <= 1.0
    print('%s model=%s against %s model=%s' % (best.name, best.model, base.name, base.model))
    print('worst deviation %.2f m %.2f rad against %.2f m %.2f rad' % (b['worst_pos'], b['worst_ori'], a['worst_pos'], a['worst_ori']))
    print('%s: ratios position %.3f, orientation %.3f (limit %.2f), velocity %.3f (limit 1), acceleration %.3f; on time %.1f %% against %.1f %%'
          % ('PASS' if ok else 'FAIL', ratio['pos'], ratio['ori'], HALF, ratio['vel'], ratio['acc'], b['on_time'], a['on_time']))
    return 0 if ok else 1


def selftest(nearest):
    def states(t, side=0.0, yaw=0.0):
        n = len(t)
        return {'t': t, 'pos': np.stack([t, np.full(n, side), np.full(n, 2.0)], axis=1),
                'quat': np.tile([0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)], (n, 1)),
                'vel': np.tile([1.0, 0.0, 0.0], (n, 1)), 'acc': np.zeros((n, 3))}
    planned = states(10.0 + PLAN_SAMPLE_S * np.arange(1, 21))
    flown_t = np.arange(8.0, 14.0, 0.01)
    late = states(flown_t)
    late['t'] = late['t'] + 0.1
    ten_deg = math.radians(10.0)
    cases = [('equal', states(flown_t), {'pos': 0.0, 'ori': 0.0, 'on_time': 100.0}),
             ('0.1 s late at 1 m/s', late, {'pos': 0.10, 'ori': 0.0}),
             ('0.2 m to the side', states(flown_t, side=0.2), {'pos': 0.20, 'ori': 0.0, 'on_time': 0.0}),
             ('10 deg of yaw', states(flown_t, yaw=ten_deg), {'pos': 0.0, 'ori': ten_deg, 'on_time': 0.0})]
    bad = 0
    for name, flown, want in cases:
        got = path_summary([planned], flown, nearest)
        ok = all(abs(got[k] - v) <= SELFTEST_EPS for k, v in want.items())
        bad += not ok
        print('%s %s: %s (want %s)' % ('ok  ' if ok else 'FAIL', name, ', '.join('%s %.4f' % (k, got[k]) for k in want), ', '.join('%s %.4f' % kv for kv in want.items())))
    print('selftest: %s' % ('FAIL' if bad else 'PASS'))
    return 1 if bad else 0


def main():
    mode, rest = (sys.argv[1] if len(sys.argv) > 1 else ''), sys.argv[2:]
    if mode == 'selftest':
        sys.exit(selftest(rest == ['--nearest']))
    if mode == 'path' and rest:
        sys.exit(path_report([PlannedRun(r) for r in rest]))
    if mode == 'against' and len(rest) == 2:
        sys.exit(against(PlannedRun(rest[0]), PlannedRun(rest[1])))
    if mode not in ('switches', 'report') or not rest:
        sys.exit(__doc__)
    runs = [Run(r) for r in rest]
    sys.exit(switches(runs) if mode == 'switches' else report(runs))


if __name__ == '__main__':
    main()
