# Campaign files for `run_campaign.sh`

One parameterized driver (`../run_campaign.sh`, with its world tables and run supervisor) runs every experiment
campaign. Each campaign is a small sourced-bash file here. Settings reach the stack as
environment variables, no config file is edited.

## Run

```bash
cd ..
./run_campaign.sh --dry-run   campaigns/aep_smoke.conf   # print settings and commands, no launch
./run_campaign.sh             campaigns/aep_smoke.conf   # run + eval
./run_campaign.sh -N 5        campaigns/aep_smoke.conf   # override target good runs
./run_campaign.sh -T 900      campaigns/aep_smoke.conf   # override the per-run time limit
./run_campaign.sh --eval-only campaigns/aep_smoke.conf   # re-evaluate existing runs
./run_campaign.sh --no-eval   campaigns/aep_smoke.conf   # runs only
```

`--dry-run` prints the resolved world, planner and per-condition settings plus the
supervise/eval commands it *would* run. It never touches the container or tmux and writes
nothing in the repo.

## Campaign fields

| field | values | meaning |
|-------|--------|---------|
| `WORLD` | `school` \| `police` \| `warehouse` \| `multistory` \| `big_maze` \| `maze` | world, spawn and regions from `uav_gazebo_environments/config/<world>.yaml`, plus the per-world planner tables in `run_campaign.sh` |
| `PLANNER` | `aep` \| `nbvp` \| `kaep` \| `krhnbvp` \| `kinobench` | planner launched by `planner.launch` (`kinobench` is the tracking bench) |
| `N` | int | target **good** runs per condition (supervise tops up to this) |
| `T` | seconds | wall-clock kill per run, empty = world time limit + 50 s |
| `EARLY_STOP` | `true` \| `false` | stop ~`GRACE` s after the planner self-terminates, pad the coverage curve |
| `GRACE` | seconds | early-stop grace (default 60.0) |
| `KEEP_FOLDER` | `multi_series_<name>` | where the stage-2 render is moved |
| `SUMMARY` | filename | decision summary written under `variants_logs/` |
| `RESTORE` | `true` \| `false` | reset the exported settings to school / AEP marginal at the end (default true) |
| `MAP_KEEP` | int | after evaluation keep every `MAP_KEEP`-th voxblox map and the last (default 5) |
| `BENCH_SUITE` | suite names, e.g. `batch_check` \| `timing` \| `accuracy` | empty (default) runs without benchmark mode; set, it turns benchmark mode on and runs these suites (`planner_helpers.cpp` `runBenchSuite`) |
| `CONDITIONS` | array | one line per condition (see below) |

`VOXEL_SIZE` (default 0.2, or from the environment) can also be set in the conf.

## Condition format

**AEP:** `label|gain|_|rrt_star|objective|N_max|N_termination|N_min_nodes|split`
- `gain` = `abs` \| `marg` \| `control` (`control` = absolute gain)
- `rrt_star` = `false` \| `true` (optional, default false)
- `objective` = `expdecay` \| `rate_L` (optional, default expdecay)
- node set (optional, empty keeps the world default)
- `split` = `false` \| `true` (optional, default false): marginal gain on the ancestor-parallel path instead of the fused kernel

**RH_NBVP:** `label|gain|nmax|nterm|step|fixed|optyaw|objective|horizon|rrt_star`
- `gain` = `abs` \| `marg`
- `nterm` MUST be `> nmax` (receding-horizon ceiling, asserted)
- `fixed` = `fixed_step` (true = every edge == step_size)
- `optyaw` = `optimize_yaw` (optional, default true)
- `objective` = `expdecay` \| `rate_L` (optional, default expdecay)
- `horizon` = execution horizon in steps (optional, default 1)
- `rrt_star` = `false` \| `true` (optional, default false)

## Presets

| conf | what it runs |
|------|--------------|
| `aep_smoke.conf`, `nbvp_smoke.conf` | one short run, pipeline check |
| `kaep_smoke.conf` | one short KAEP run at N 250/500/500 with one quadrotor model, kinodynamic planner and batched gain check |
| `school_kaep_models.conf` | school, one full KAEP run per quadrotor model (`path/kino_model`) at N 250/500/500 |
| `krh_nbvp_smoke.conf` | one short KRH-NBVP run, kinodynamic receding-horizon planner check |
| `school_kaep.conf`, `school_krh_nbvp.conf` | school, 5 KAEP or KRH-NBVP runs at the 30 min limit, the RA-L Table IV school setting (N_max 50 and N_termination 300: `school_kaep.conf` sets them, KRH-NBVP takes them from its yaml) |
| `kino_bench.conf` | the tracking bench (`KinoBench`): seeded kinodynamic edge sets flown through the planners' reference path west of the school, for `tracking_metrics.py` |
| `aep_fused_full.conf`, `aep_split_full.conf` | one full AEP marginal school exploration, fused or ancestor-parallel, benchmark off, to compare planning time |
| `aep_fused_check.conf`, `aep_split_check.conf` | one short AEP marginal run, fused or ancestor-parallel, each batch checked against the per-node reference (`[bench_batch_check]` in rosout) |
| `aep_rrtstar_smoke.conf`, `nbvp_rrtstar_smoke.conf` | one short school run per gain with the RRT* local tree, each replan checked against a fresh whole-tree evaluation (`[rescore_check]` in rosout) |
| `school_aep_rrtstar.conf`, `school_nbvp_rrtstar.conf` | school, G_all, plain RRT vs RRT* local tree; AEP 10v10, RH-NBVP 5v5 |
| `aep_school_GL.conf`, `nbvp_school_GL.conf` | school, rate_L objective, absolute vs marginal |
| `nbvp_school_yawopt.conf` | school RH-NBVP with yaw optimization, absolute vs marginal |
| `nbvp_school_nmax_sweep.conf` | school RH-NBVP node-count sweep |
| `nbvp_school_step_fixed.conf` | school RH-NBVP fixed step |
| `school_nbvp_fixedstep_{50_300,500_1000,1000_1500}.conf` | school RH-NBVP fixed-step node sets |
| `warehouse_aep.conf`, `warehouse_nbvp.conf` | warehouse, absolute vs marginal |
| `multistory_n10.conf`, `multistory_nbvp.conf` | multistory, absolute vs marginal |
| `big_maze_aep.conf`, `big_maze_nbvp.conf` | big maze, absolute vs marginal |
| `big_maze_nbvp_GL.conf` | big maze RH-NBVP, rate_L objective |
| `big_maze_nbvp_h3_10v10.conf`, `big_maze_nbvp_h5.conf` | big maze RH-NBVP execution horizon 3 and 5 |
| `maze_aep.conf`, `maze_nbvp.conf` | maze (RA-L values), one marginal run each, volume eval, early stop |

Shared infra: `run_experiments.sh`, `environment.sh`, `session.yml`,
`start.sh`, `kill.sh`.
