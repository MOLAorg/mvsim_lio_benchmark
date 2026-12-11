# Submitting results to the MVSim-SLAM-Bench leaderboards

The leaderboards at <https://benchmarks.mrpt.org> score odometry and SLAM estimates on two kinds
of splits:

- **Public split**: the 30 sequences of this repository, whose ground truth is public. For
  development and ablations; every plot is shown.
- **Test sets**: new sequences whose ground truth stays on the server. Their sensor data is on
  the Hugging Face Hub with a `sequences.tsv` that lists each sequence and the span of its
  stamps, without ground truth. Submissions are limited per account (quotas on the site).

A submission is one ZIP file with one trajectory per sequence. The server checks it at upload
with `submission.py`, the same code as `check_submission.py` here, so check your file before
uploading it.

## ZIP file

- One trajectory per sequence, named `<world>__<traj>.tum` (two underscores, the names of the
  data folders: `office__walk.tum`), at the root of the ZIP file or all inside one top-level
  folder. Other files are ignored; a `README.txt` with the method and its settings is welcome.
- A sequence without a trajectory is scored as a failure; the upload is not rejected for it.
- Limits: 100 MB compressed, 500 MB uncompressed, 200 entries, 200 MB per file, a compression
  ratio of at most 200 per file. No links, absolute paths or `..` in the names.

## Trajectory files

- TUM text format: `t x y z qx qy qz qw` per line, `#` starts a comment. ASCII only.
- `t`: seconds of the dataset clock, the stamps of the rawlogs and ROS 2 bags (sequences start
  at t = 100 s). The ground truth is evaluated at each of your stamps from the exact trajectory
  spline of the simulation, so stamping a sweep at its start, middle or end is your choice, but
  each pose must be the pose at its stamp.
- Pose of the declared frame in any fixed world frame (the evaluation aligns it):
  - `base_link` (default), the frame of the ground truth;
  - `lidar`, the LiDAR of the published rigs, 0.75 m above `base_link` (as in `eval_traj.py`).
- At least 10 poses with stamps inside the sequence, at any rate; at most 2,000,000 poses.
- Lines are sorted by stamp on reading and repeated stamps dropped: give one pose per stamp.
  Quaternions are normalized; a file is rejected if any quaternion norm is off by more than
  0.01, or if it holds a non-finite value.

## Metadata

The upload form asks for: the method (an existing entry of yours or a new one), its version or
commit, the sensors it used (LiDAR, IMU, stereo, fisheye, GNSS), loop closure (yes/no), online
(causal) or offline, learned components (yes/no), the frame of the poses, and optionally the
hardware, the runtime (mean real-time factor, shown as declared) and notes. The sensors decide
the track: LO, LIO, VO/VIO, LVIO; entries that use GNSS go to their own track.

## Checking and packing locally

```bash
# Pack a folder of <world>__<traj>.tum files and check the result:
python3 evaluation/make_submission.py -o submission.zip my_results/
# Or pack the runs of evaluation/run_lio.py for one variant and method:
python3 evaluation/make_submission.py -o submission.zip --runs ~/mvsim_lio_eval/runs \
    --variant os1_32-real-rolling --method mola_lio
# Check a ZIP file against the public split, or against a test set's sequences.tsv:
python3 evaluation/check_submission.py submission.zip
python3 evaluation/check_submission.py submission.zip --sequences sequences.tsv
```

Both need only NumPy. On the public split, `eval_traj.py` (NumPy and SciPy) gives the scores the
server computes.

## Scoring

Each trajectory is scored by `eval_traj.py` at the commit shown with every result: SE(3)
alignment without scale, then APE (RMSE of the position error), relative translation and
rotation errors over 10 m and 50 m segments (RTE10, RTE50, RRE10), end-point drift, and an RTE
curve over 5 to 200 m for the plots. A sequence fails when the estimate covers less than 90 % of
it, its path length is off by more than 25 %, or its APE exceeds 10 % of the path length.
Leaderboard values are means or medians over all the sequences of a split, with failed and
missing sequences counted at fixed caps (APE at 10 % of the path length), so every entry is
ranked over the same sequences. The site's scoring page gives the caps.

## Rules (summary; the site's rules page is the reference)

- One account per person; a team may share one method entry.
- One configuration per method for all the sequences of a test set, chosen without them; no
  manual intervention or tuning per sequence.
- The test sensor data must not be used to train or tune a method.
- Declare the sensors honestly. The wheel odometry of the public sequences is derived from the
  ground truth: it must not be used (the test sets do not have it).
- The organizers may ask for code or binaries to check an entry, and may hide entries that
  break the rules.
