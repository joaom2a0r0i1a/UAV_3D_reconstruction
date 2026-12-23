#!/usr/bin/env python3
import os, math, re, sys
import rosbag
from path_vel_at95 import DATA, TOPIC, t95_of, stats, label_runs, print_label_header

LINE_RE = re.compile(r'computed in ([0-9.]+) ms')
REPLAN_RE = re.compile(r'Replan planning time ([0-9.]+) ms')
GENERATION_RE = re.compile(r'Tree generation time ([0-9.]+) ms')
GLOBAL_TAG = 'Global tree'
GLOBAL_MARK = 'Going to Global Planning'
PLANNER_NODE = '/planner_node'
BAG_RE = re.compile(r'\[FLAG\] Rosbag: (\S+)')
TOTAL_RE = re.compile(r'total_planning_time_ms=([0-9.]+) iterations=(\d+)')
NAN = float('nan')


def timing_lines(bag_path):
    with rosbag.Bag(bag_path) as bag:
        t0 = next(bag.read_messages(topics=[TOPIC]))[1].header.stamp.to_sec()
        tree, replan, went_global, generation = [], [], False, NAN
        for _, msg, _ in bag.read_messages(topics=['/rosout']):
            if not msg.name.endswith(PLANNER_NODE):
                continue
            t = msg.header.stamp.to_sec() - t0
            went_global = went_global or GLOBAL_MARK in msg.msg
            replan_match = REPLAN_RE.search(msg.msg)
            generation_match = GENERATION_RE.search(msg.msg)
            tree_match = LINE_RE.search(msg.msg)
            if generation_match:
                generation = float(generation_match.group(1))
            elif replan_match:
                replan.append((t, went_global, float(replan_match.group(1)), generation))
                went_global, generation = False, NAN
            elif tree_match:
                tree.append((t, GLOBAL_TAG in msg.msg, float(tree_match.group(1)), NAN))
    return (replan, 'replan') if replan else (tree, 'tree')


def mean(v):
    return sum(v) / len(v) if v else NAN


def fmt(v, p=1):
    _, m, s = stats([x for x in v if not math.isnan(x)])
    return f'{m:.{p}f}+/-{s:.{p}f}'


if __name__ == '__main__':
    for L in sys.argv[1:]:
        ld = os.path.join(DATA, L)
        runs = label_runs(ld)
        cols = {k: [] for k in ('replans', 'mean', 'local', 'global', 'plan95', 'total', 'planstep', 'generation', 'evaluation')}
        sources = {'replan': 0, 'tree': 0}
        print_label_header(L)
        for r in runs:
            name = os.path.basename(r)
            with open(os.path.join(r, 'data_log.txt')) as f:
                log = f.read()
            b = BAG_RE.search(log)
            bag = os.path.join(ld, 'tmp_bags', b.group(1) + '.bag') if b else None
            if bag is None or not os.path.exists(bag):
                print(f'  {name}: no bag -> excluded')
                continue
            lines, source = timing_lines(bag)
            if not lines:
                print(f'  {name}: no timing lines -> excluded')
                continue
            sources[source] += 1
            loc = [ms for _, g, ms, _ in lines if not g]
            glo = [ms for _, g, ms, _ in lines if g]
            split = [(gen, ms - gen) for _, _, ms, gen in lines if not math.isnan(gen)]
            generation, evaluation = mean([gen for gen, _ in split]), mean([ev for _, ev in split])
            total = sum(ms for _, _, ms, _ in lines) / 1000.0
            t95 = t95_of(os.path.join(r, 'voxblox_data.csv'))
            plan95 = NAN if t95 is None else sum(ms for t, _, ms, _ in lines if t <= t95) / 1000.0
            tot = TOTAL_RE.search(log)
            planstep = float(tot.group(1)) / 1000.0 if tot else NAN
            iters = tot.group(2) if tot else 'n/a'
            t95s = f'{t95/60:6.2f}min' if t95 is not None else ' never'
            p95s = f'{plan95:6.1f}s' if t95 is not None else ' never'
            for k, v in (('replans', len(lines)), ('mean', mean(loc + glo)), ('local', mean(loc)), ('global', mean(glo)),
                         ('plan95', plan95), ('total', total), ('planstep', planstep),
                         ('generation', generation), ('evaluation', evaluation)):
                cols[k].append(v)
            print(f'  {name}: replans={len(lines)} (local {len(loc)}, global {len(glo)})  '
                  f'mean={mean(loc + glo):.1f}ms (local {mean(loc):.1f}, global {mean(glo):.1f}; '
                  f'generation {generation:.1f}, evaluation {evaluation:.1f})  '
                  f't95={t95s}  plan@95={p95s}  total={total:6.1f}s  planStep={planstep:6.1f}s  iterations={iters}')
        k95 = sum(1 for x in cols['plan95'] if not math.isnan(x))
        print(f'  timing source: Replan lines in {sources["replan"]} runs, tree lines in {sources["tree"]} runs')
        print(f'  -> N={len(cols["replans"])}/{len(runs)}  replans={fmt(cols["replans"])}  mean={fmt(cols["mean"])}ms  '
              f'local={fmt(cols["local"])}ms  global={fmt(cols["global"])}ms  '
              f'generation={fmt(cols["generation"])}ms  evaluation={fmt(cols["evaluation"])}ms  '
              f'plan@95={fmt(cols["plan95"])}s ({k95}/{len(cols["replans"])} reached)  '
              f'total={fmt(cols["total"])}s  planStep={fmt(cols["planstep"])}s')
