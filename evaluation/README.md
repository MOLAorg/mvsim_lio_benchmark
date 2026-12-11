# Evaluation code

The scripts that ran the eight LiDAR(-inertial) odometry configurations on the benchmark and
scored them, as used for the paper.

| Script | Does |
|---|---|
| `run_lio.py` | Runs methods on variants and sequences: one job per (variant, sequence, method), single-threaded, pinned to one core, under a memory cap. Writes `<method>.tum`, `.log` and `.time` (wall, CPU time, max RSS). |
| `eval_traj.py` | Scores trajectories against the exact ground truth (the generator's spline at each estimate's stamps): APE, RTE, drift, failures. `--gt-root` reads the knots from another folder (a test set); `--rte-curve` adds the RTE and RRE over 5 to 200 m. |
| `submission.py`, `check_submission.py`, `make_submission.py` | The checks the leaderboard server runs on an uploaded ZIP file, and the tools to pack and check one ([SUBMISSION.md](SUBMISSION.md)). Tests: `python3 -m pytest evaluation/tests`. |
| `collect.py` | Runs `eval_traj.py` over a batch and gathers the metric tables. |
| `make_maps.py`, `map_metrics.py` | Reference map (clean global-shutter sweeps at the true poses) and the map of each estimate; accuracy, completeness, F-score. Needs `tools/map_export`. |
| `tuning.py` | The equal-budget tuning grid (`configs/tuning.json`) and the selection on the training sequences (`configs/tuned.json`). |
| `difficulty.py` | Difficulty classes of the sequences and results per class. |
| `vertical_tilt.py` | APE after a yaw and translation fit (first attitude given) and the tilt error. |
| `observability/` | Method-independent observability of the sweeps along the true trajectories (Cramer-Rao bound against the reference map, shifts along the direction of travel). |
| `lidar_validation/` | The comparison of the LiDAR error model with real Ouster sensors (its own README). |

`configs/` holds the method configurations (`*-bench.yaml`), the tuning grid and picks
([TUNING.md](TUNING.md)), and the per-run overrides (`overrides.json`, e.g. map extents).
[`results/`](results/) holds the per-run metrics of the paper. `offsets.json` sets each method's
stamp convention for the evaluation.

## Methods

Every method runs through its MOLA wrapper, which reads the rawlogs directly. `COMMITS.tsv`
lists the repositories and commits of the build used for the paper (Release, `-O3 -DNDEBUG`,
ROS 2 lyrical). The wrappers' deterministic options make repeated runs bit-identical.
For FAST-LIO2 it lists the wrapper's first public commit, which gives the paper's trajectories
byte for byte (checked on the 30 sequences of `os1_32-real-rolling`).

## Environment

| Variable | Default | Meaning |
|---|---|---|
| `LIO_DATA` | `~/mvsim_lio` | The dataset, as downloaded from the Hub (`<world>/<traj>/<variant>.rawlog`). |
| `LIO_ROOT` | `~/mvsim_lio_eval` | Runs (`runs/`) and results (`results/`). |
| `LIO_WS` | `~/ros2_ws/install` | The ROS 2 install with the methods. |
| `LIO_UNDERLAY` | (none) | Optional install sourced between ROS and `LIO_WS`. |

Example, the defaults of all methods on the two OS1-32 `real` variants:

```bash
python3 evaluation/run_lio.py \
  --variants os1_32-real-global,os1_32-real-rolling \
  --methods mola_lo,mola_lio,kiss,glim,dlio,fastlio2,ellipselio,trajlo \
  --cores-file cores.txt --max-jobs 8 --mem-cap-gb 16
python3 evaluation/collect.py --no-tar
```

`cores.txt` lists the cores the jobs may use, comma-separated, with ranges (e.g. `0-7,16`); it is
re-read before each launch. Traj-LO runs on rolling-shutter variants only.

## Visual-inertial evaluation (`vio/`)

For renders with cameras. `tools/rawlog_tools/rawlog-to-euroc` exports a render
to the EuRoC layout with Kalibr calibration files, which VIO methods read
directly; `vio/eval_vio.py` gives the APE of an IMU-frame estimate (TUM, or the
OpenVINS state file) against the export's ground truth, with SE(3) and yaw-only
(4-DoF) alignment:

```bash
rawlog-to-euroc --gray --threads 8 seq.rawlog seq_euroc
python3 evaluation/vio/eval_vio.py seq_euroc/mav0/state_groundtruth_estimate0/data.csv est.tum
```

Runners and configurations of GPL-licensed methods are kept in a separate
repository.
