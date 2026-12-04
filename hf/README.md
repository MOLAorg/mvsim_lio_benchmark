---
license: cc-by-4.0
pretty_name: MVSim-SLAM-Bench
tags:
- robotics
- lidar
- imu
- lidar-inertial-odometry
- lidar-odometry
- visual-inertial-odometry
- stereo
- fisheye
- gnss
- slam
- point-cloud
- simulation
- synthetic
- semantic-labels
- mrpt
task_categories:
- robotics
size_categories:
- n<1K
viewer: false
---

# MVSim-SLAM-Bench: a simulated LiDAR, visual, inertial and GNSS benchmark with exact ground truth

Formerly MVSim-LIO (old links redirect here). Release `v3.0` added stereo, fisheye and GNSS data
along the same trajectories; `v3.1` fixed the camera images of two worlds, and `v3.2` makes the
stereo images follow the released lens model exactly. Only the latest release is hosted.

Paper: [arXiv:2611.35334](https://arxiv.org/abs/2611.35334). Videos of the 30 sequences: [YouTube playlist](https://www.youtube.com/playlist?list=PLOGa9iu7vgXI).

![Exact ground-truth maps and trajectories of six of the worlds, with the camera view](https://huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench/resolve/main/assets/banner.gif)

<sub>Exact maps (noise-free sweeps at the true poses) revealed along the ground-truth trajectory, with the field of view of the left stereo camera at the sensor; right: that camera at the same instant, and the MVSim world.</sub>

15 [MVSim](https://github.com/MRPT/mvsim) worlds and 30 predefined 6-DoF trajectories
(20.1 km, 148 minutes) of five carriers (car, UGV, legged, hand-held, quadruped dog), rendered
as MRPT `.rawlog` datasets: a rotating 3D LiDAR with per-point timestamps, a 200 Hz IMU and
wheel odometry, with exact ground truth. Each trajectory is rendered with ten sensor variants
(300 sequences, 452 GB); the tenth adds a gray stereo pair, a 190 deg fisheye camera
and two GNSS receivers (532 thousand images), with the LiDAR and IMU data of the realistic
OS1-32 variant.

- **Exact ground truth**: the trajectory is the simulator's input (a C2 spline you can evaluate
  at any time), and the map is the world's analytic geometry. No GNSS/INS, total station or TLS
  registration error, no extrinsic calibration or time synchronization error.
- **Paired variants**: every trajectory is rendered with global and rolling shutter, and with
  three noise levels (noise-free, Gaussian, and a realistic LiDAR error model), sharing the same
  random seeds, so that each factor can be studied on its own.
- **Realistic sensor errors**: range noise growing with range, a beam model (footprint spread on
  oblique surfaces, mixed returns at depth edges), dropouts of weak returns at long range and
  grazing incidence, and per-beam calibration errors, with parameters drawn per sequence from
  ranges that bracket two real Ouster sensors; MEMS-grade IMU noise with bias random walk.
- **Cameras and GNSS**: stereo (752x480) and fisheye (640x640) at 20 Hz with motion blur,
  vignetting and noise, rendered from textured worlds; GNSS fixes whose quality and outages
  follow the sky the antenna sees. Exact calibration, and the GNSS errors and IMU biases as
  ground truth.
- **Per-point semantic and instance labels**.

Uses: evaluation of LiDAR, LiDAR-inertial, visual-inertial, LiDAR-visual-inertial and GNSS-aided
odometry and SLAM, on scenes that range from well
constrained (streets, campus) to degenerate (tunnel, open field, greenhouse aisles), with
controlled sensor noise and motion distortion; and training data for learning-based methods,
with ground truth free of any error.

## Download

With the [Hugging Face CLI](https://huggingface.co/docs/huggingface_hub/guides/cli) (`hf`); add
`--revision v3.2` to pin this release:

```bash
# The cameras and GNSS of one sequence (rawlog, images, calibration, ground truth; 3.3 GB):
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --local-dir mvsim_lio \
  --include "office/spins/os1_32_cam-real-rolling*" --include "office/spins/gt_200hz.tum"

# Everything but the plain-text copy (452 GB):
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --local-dir mvsim_lio --exclude "text/*"

# The plain-text copy of one variant, with its reader:
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --local-dir mvsim_lio \
  --include "text/*/*/os1_32-real-rolling/*" --include "text/*/*/gt_200hz.tum.xz" \
  --include "text/README.md" --include "text/mvsim_lio_text.py"

# One variant, with the 200 Hz ground truth of every sequence:
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --local-dir mvsim_lio \
  --include "*/*/os1_32-real-rolling.*" --include "*/*/gt_200hz.tum"

# One sequence, all its variants:
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --local-dir mvsim_lio --include "office/spins/*"
```

**For AI agents and scripts**: repository `MOLAorg/MVSim-SLAM-Bench`, repo type `dataset`, revision
`v3.2`, public. Read `MANIFEST.tsv` first (`path`, `bytes`, `sha256` of every rawlog, ground truth
and metadata file) and select files from it rather than listing the repository; `SHA256SUMS`
checks a download (`sha256sum -c --ignore-missing SHA256SUMS`). Paths are
`<world>/<trajectory>/<variant>.{rawlog,gt.tum,lidar1.gt.tum,gen.log,counts.json}`,
`<variant>.errors.json` (`real` variants), `<world>/<trajectory>/gt_200hz.tum`, and
`text/<world>/<trajectory>/<variant>/` for the plain-text copy (Python and NumPy reader
`text/mvsim_lio_text.py`). The camera variant `os1_32_cam-real-rolling` adds `os1_32_cam-real-rolling_Images.tar` and
`os1_32_cam-real-rolling.{gt.yaml,camchain.yaml,imu0.yaml,gnss_rtk.gnss.txt,gnss_spp.gnss.txt,imu1.bias.txt,renderer.txt}`.

```python
from huggingface_hub import hf_hub_download, snapshot_download

manifest = hf_hub_download("MOLAorg/MVSim-SLAM-Bench", "MANIFEST.tsv", repo_type="dataset", revision="v3.2")
root = snapshot_download("MOLAorg/MVSim-SLAM-Bench", repo_type="dataset", revision="v3.2", local_dir="mvsim_lio",
                         allow_patterns=["office/spins/os1_32-real-rolling.*", "office/spins/gt_200hz.tum"])
```

The worlds, trajectories, generator, ground-truth tools and evaluation code are on GitHub:
[MOLAorg/mvsim_lio_benchmark](https://github.com/MOLAorg/mvsim_lio_benchmark).

Size of each variant (all 30 sequences):

| variant | size | variant | size |
|---|---|---|---|
| `os1_32-clean-global` | 21.5 GB | `os1_32-real-rolling` | 25.9 GB |
| `os1_32-clean-rolling` | 22.1 GB | `vlp16-noisy-rolling` | 24.0 GB |
| `os1_32-noisy-global` | 25.5 GB | `os1_64-noisy-rolling` | 50.6 GB |
| `os1_32-noisy-rolling` | 25.9 GB | `os1_64-real-rolling` | 50.5 GB |
| `os1_32-real-global` | 25.4 GB | `os1_32_cam-real-rolling` | 180.7 GB |
| `gt_200hz.tum` (shared) | 0.2 GB | | |

Each file's size and SHA-256 checksum are in `MANIFEST.tsv` and `SHA256SUMS`
(`sha256sum -c SHA256SUMS` in the download directory; with a partial download, check only the
lines of the files you have).

## Sequences

Every trajectory starts and ends with 3 s at rest (for IMU initialization).

<!-- BEGIN sequences -->
| sequence | carrier | duration | length | max speed | max yaw rate | max pitch / roll | z range | video |
|---|---|---|---|---|---|---|---|---|
| `apartment_building/dog_floors` | dog | 7:32 | 273 m | 1.4 m/s | 118 deg/s | 29 / 2 deg | 6.0 m | [video](https://youtu.be/piqnzBqCbOs) |
| `apartment_building/dog_stairs` | dog | 3:21 | 121 m | 1.6 m/s | 122 deg/s | 29 / 2 deg | 6.0 m | [video](https://youtu.be/X_gtuQjRQOU) |
| `campus/long_tour` | ugv | 15:13 | 1796 m | 2.0 m/s | 91 deg/s | 2 / 2 deg | 5.6 m | [video](https://youtu.be/wrBMtBB_zG0) |
| `campus/ring_drive` | car | 6:19 | 2792 m | 8.0 m/s | 47 deg/s | 2 / 2 deg | 4.2 m | [video](https://youtu.be/jPuWgkfogf4) |
| `forest/trail_loop` | legged | 5:40 | 425 m | 1.5 m/s | 22 deg/s | 12 / 11 deg | 8.0 m | [video](https://youtu.be/BWQdYvxYmcs) |
| `forest/crossing` | ugv | 2:17 | 195 m | 1.5 m/s | 5 deg/s | 11 / 10 deg | 6.4 m | [video](https://youtu.be/dLMtObLlke0) |
| `greenhouse/aisles` | ugv | 6:07 | 414 m | 1.2 m/s | 82 deg/s | 0 / 0 deg | 0.0 m | [video](https://youtu.be/IPupT-H1a2w) |
| `greenhouse/walk` | handheld | 4:14 | 265 m | 1.2 m/s | 93 deg/s | 1 / 1 deg | 0.0 m | [video](https://youtu.be/HK1BdJLspHE) |
| `office/walk` | handheld | 3:53 | 226 m | 1.3 m/s | 96 deg/s | 1 / 2 deg | 0.1 m | [video](https://youtu.be/Js8jcqeDHQs) |
| `office/spins` | ugv | 2:39 | 120 m | 1.0 m/s | 179 deg/s | 0 / 0 deg | 0.0 m | [video](https://youtu.be/G4Z-nCmaTow) |
| `open_field/lap` | ugv | 6:33 | 769 m | 2.0 m/s | 66 deg/s | 5 / 4 deg | 7.2 m | [video](https://youtu.be/r47KEudpeZM) |
| `open_field/zigzag` | ugv | 4:42 | 702 m | 3.0 m/s | 169 deg/s | 5 / 5 deg | 7.4 m | [video](https://youtu.be/DTwXunNyGyM) |
| `orchard/rows` | ugv | 7:53 | 696 m | 1.5 m/s | 82 deg/s | 3 / 3 deg | 4.5 m | [video](https://youtu.be/MkuhTAE6evU) |
| `orchard/headland` | ugv | 3:41 | 525 m | 2.5 m/s | 82 deg/s | 2 / 3 deg | 5.5 m | [video](https://youtu.be/5gNddshgdog) |
| `parking_garage/walk_down` | handheld | 4:01 | 315 m | 1.5 m/s | 96 deg/s | 10 / 2 deg | 6.5 m | [video](https://youtu.be/D7UQABc3fqo) |
| `parking_garage/up_down` | car | 2:51 | 565 m | 3.5 m/s | 74 deg/s | 9 / 0 deg | 6.4 m | [video](https://youtu.be/bgzKvcBuzO0) |
| `parking_lot/search` | car | 3:42 | 934 m | 4.5 m/s | 47 deg/s | 0 / 0 deg | 0.0 m | [video](https://youtu.be/VOFqdXGSTGk) |
| `parking_lot/ugv_loop` | ugv | 5:10 | 569 m | 2.0 m/s | 143 deg/s | 0 / 0 deg | 0.0 m | [video](https://youtu.be/k-XliPu6zHo) |
| `rough_terrain/hill_loop` | ugv | 6:58 | 623 m | 1.6 m/s | 72 deg/s | 22 / 19 deg | 14.1 m | [video](https://youtu.be/xP4i6IhtD0c) |
| `rough_terrain/traverse_fast` | ugv | 1:57 | 329 m | 3.2 m/s | 35 deg/s | 22 / 13 deg | 11.4 m | [video](https://youtu.be/wOEiasbI4BM) |
| `stair_course/dog_course` | dog | 2:40 | 110 m | 1.5 m/s | 134 deg/s | 30 / 2 deg | 6.0 m | [video](https://youtu.be/whLs4hjWBhc) |
| `stairwell/dog_floors` | dog | 3:49 | 163 m | 1.4 m/s | 100 deg/s | 30 / 2 deg | 7.0 m | [video](https://youtu.be/IOXMzudObh0) |
| `stairwell/legged_floors` | legged | 4:48 | 207 m | 1.0 m/s | 87 deg/s | 32 / 1 deg | 7.0 m | [video](https://youtu.be/CDTS83rV_kk) |
| `stairwell/handheld_stairs` | handheld | 2:40 | 118 m | 1.2 m/s | 85 deg/s | 7 / 1 deg | 3.5 m | [video](https://youtu.be/NTE-214JdHI) |
| `tunnel/car_through` | car | 2:28 | 1782 m | 15.0 m/s | 32 deg/s | 0 / 0 deg | 0.0 m | [video](https://youtu.be/UewJ-Ie2i4g) |
| `tunnel/ugv_inspection` | ugv | 5:28 | 798 m | 2.5 m/s | 2 deg/s | 0 / 0 deg | 0.0 m | [video](https://youtu.be/Al5AnZ3vIsA) |
| `urban_street/car_loops` | car | 5:48 | 2935 m | 10.0 m/s | 47 deg/s | 0 / 0 deg | 0.0 m | [video](https://youtu.be/WVjCPOnBSx4) |
| `urban_street/pedestrian` | handheld | 8:23 | 671 m | 1.5 m/s | 90 deg/s | 5 / 2 deg | 0.2 m | [video](https://youtu.be/zn8UAamDHGk) |
| `warehouse/aisles` | ugv | 3:38 | 410 m | 2.0 m/s | 82 deg/s | 0 / 0 deg | 0.0 m | [video](https://youtu.be/C5xC29YIsm8) |
| `warehouse/walk` | handheld | 3:20 | 260 m | 1.4 m/s | 88 deg/s | 1 / 2 deg | 0.1 m | [video](https://youtu.be/HnwCLYiKU1M) |

Videos: the cameras, the LiDAR, the IMU and the GNSS of each sequence in real time (4K, camera variant); all of them in [this playlist](https://www.youtube.com/playlist?list=PLOGa9iu7vgXI).
<!-- END sequences -->

The worlds: an apartment building and a stairwell building (stairs, identical floors), a
university campus, a forest on hills, a multi-span greenhouse, an office floor (a long
corridor), an open field with few features, an orchard, a three-level parking garage, an
open-air parking lot, rough terrain with boulders, a courtyard with straight and spiral stairs,
a 735 m road tunnel, a city grid, and a logistics warehouse with pallet racks.

## Sensors and variants

Files are named `<rig>-<noise>-<shutter>`:

| variant | LiDAR | LiDAR noise | IMU noise | shutter |
|---|---|---|---|---|
| `os1_32-clean-global` | OS1-32 style | none | none | global |
| `os1_32-clean-rolling` | OS1-32 style | none | none | rolling |
| `os1_32-noisy-global` | OS1-32 style | 2 cm | MEMS | global |
| `os1_32-noisy-rolling` | OS1-32 style | 2 cm | MEMS | rolling |
| `os1_32-real-global` | OS1-32 style | realistic error model | MEMS | global |
| `os1_32-real-rolling` | OS1-32 style | realistic error model | MEMS | rolling |
| `vlp16-noisy-rolling` | VLP-16 style | 2 cm | MEMS | rolling |
| `os1_64-noisy-rolling` | OS1-64 style | 2 cm | MEMS | rolling |
| `os1_64-real-rolling` | OS1-64 style | realistic error model | MEMS | rolling |
| `os1_32_cam-real-rolling` | OS1-32 style, plus cameras and GNSS (below) | realistic error model | MEMS | rolling |

The `real` variants are the closest to a real sensor and the intended default for
benchmarking; the others isolate one factor at a time. The noise seed depends only on the
sequence, so the variants of a sequence are paired. The `os1_64` variants differ from their
`os1_32` counterparts only in the ring count.

| rig | rings | vertical FOV | columns | rate | range |
|---|---|---|---|---|---|
| `os1_32` | 32, uniform | 45 deg (+-22.5) | 1024 | 10 Hz | 0.5 to 60 m |
| `vlp16` | 16, uniform | 30 deg (+-15) | 1808 | 10 Hz | 0.4 to 100 m |
| `os1_64` | 64, uniform | 45 deg (+-22.5) | 1024 | 10 Hz | 0.5 to 60 m |

- **Realistic error model** (`real` variants, per ray, error model v2): a beam sampled by seven
  sub-rays, whose hits form echoes (one per surface, or merged across surfaces closer than the
  echo separation) and whose strongest echo is the return, so that mixed returns at depth edges
  follow the geometry; Gaussian range noise with std `sqrt(s0^2 + (k r)^2)`; the echo's range
  spread (footprint on oblique surfaces, depth of thin objects), capped; a detection range that
  drops weak returns at long range and grazing incidence; per-ring elevation, azimuth and range
  biases. The parameters are drawn per sequence from ranges that bracket two real Ouster
  sensors, and stored next to each rawlog as `<variant>.errors.json`. The first release of the
  `real` variants used another error model (a grazing-angle cutoff and random mixed pixels).
  `v2.1` added the plain-text copy to the rawlogs of `v2.0`; `v3.0` added the camera and GNSS
  variant `os1_32_cam-real-rolling` (no other file changed); `v3.1` redrew the camera images of the
  five `apartment_building` and `stairwell` sequences, where the walls of the upper floors were drawn
  without their doors and windows; `v3.2` renders the stereo images of all 30 sequences again with the lens distortion of the renderer inverted to convergence (MRPT/mrpt#1533; before, they were up to 0.28 px off the released camera model at the image periphery) (no
  other file changed). Only the latest release is hosted; earlier ones are not kept.
- **Global shutter**: the whole sweep is cast from the pose at the sweep start; every point has
  `t = 0`.
- **Rolling shutter**: column `c` fires at `t = c * 0.1 / columns` s after the sweep start, from
  the pose at that instant. Points are given in the LiDAR frame at their own firing time
  (motion-skewed, as real drivers output them); the per-point `t` field lets a consumer de-skew
  them.
- **IMU** (`imu1`): 200 Hz angular velocity and specific force (+9.81 m/s^2 on +Z at rest) in
  the IMU frame, no orientation output. Noise in the noisy and real variants:

  | | white noise (per sample) | density | bias random walk |
  |---|---|---|---|
  | gyroscope | 3.7e-3 rad/s | 2.6e-4 rad/s/sqrt(Hz) | 2.0e-5 rad/s/sqrt(s) |
  | accelerometer | 3.2e-2 m/s^2 | 2.3e-3 m/s^2/sqrt(Hz) | 1.0e-3 m/s^2/sqrt(s) |

- **Wheel odometry** (`odom`): planar odometry at 10 Hz derived from the ground truth (1%
  relative noise in the noisy variants). It is written for every carrier, including the
  hand-held, legged and dog ones, where it is not physically meaningful: leave it out for those,
  and whenever a LiDAR-only or LiDAR-inertial method is evaluated.
- **Intensity**: not generated.

Frames: all rotations between sensor frames are identity; `lidar1` is at (0, 0, 0.75) m and
`imu1` at (0.05, -0.03, 0.45) m in `base_link`. The ground truth is the pose of `base_link`.

Conventions: world frame Z up, gravity 9.81 m/s^2 along -Z; meters, seconds, radians.
Timestamps start at `t = 100 s` in every sequence. LiDAR observations are stamped at the sweep
start; the per-point `t` is relative to that stamp. TUM files: `timestamp x y z qx qy qz qw`.

## Cameras and GNSS

The variant `os1_32_cam-real-rolling` (release `v3.0`; `v3.1` and `v3.2` redrew its images)
adds three cameras and two GNSS receivers to `os1_32-real-rolling`, along the same trajectories. Its
LiDAR, IMU and odometry data are those of `os1_32-real-rolling`, byte for byte (the same error
draws; the new sensors have their own noise streams), so that LiDAR, visual and GNSS methods run on
the same data.

| sensor | label | model | rate | pose in `base_link` |
|---|---|---|---|---|
| stereo, left | `cam0` | 752x480, radial-tangential distortion, fx 458.7 px | 20 Hz | (0.10, 0.055, 0.62) m |
| stereo, right | `cam1` | 752x480, radial-tangential distortion, fx 457.6 px | 20 Hz | (0.10, -0.055, 0.62) m |
| fisheye | `cam2` | 640x640, Kannala-Brandt, 190 deg image circle inscribed in the image | 20 Hz | (0.10, 0, 0.69) m |
| RTK GNSS | `gnss_rtk` | dual-band RTK receiver (ZED-F9P class) | 10 Hz | (-0.10, -0.10, 0.90) m |
| single-point GNSS | `gnss_spp` | single-frequency receiver (NEO-M8N class) | 5 Hz | (-0.10, 0.10, 0.90) m |

- **Cameras**: forward looking (stereo baseline 0.11 m), global shutter, 8-bit gray (Rec. 709
  luminance), rendered with OpenGL from the textured worlds (procedural textures, normal maps,
  detail textures on terrain, road markings). Image formation: 5 ms exposure with motion blur
  (up to 4 renders per image), vignetting, sRGB response and pixel noise of std 2 levels.
  Intrinsics, distortion and extrinsics are exact (in `<variant>.gt.yaml`, and as Kalibr files).
  All sensors share one clock.
- **GNSS**: NMEA fixes (GGA) of the antenna, with an ENU covariance. The solution
  quality follows the fraction of the sky above the elevation mask that the antenna sees (400
  rays against the world): RTK fixed, float or single solutions for the RTK receiver (fractions
  0.75, 0.5, 0.3), and single-point solutions of two accuracies for the other one (0.5, 0.25);
  no solution below the last level, so there is no fix indoors or in the tunnel and the
  quality drops near buildings and under trees. The plastic film of the greenhouse passes 70%
  of the signal (mostly RTK float inside). Errors: white noise plus a time-correlated
  (Gauss-Markov) term, of the level in effect. Every world has the same georeference (latitude
  37.0, longitude -2.5, height 50 m at the world origin; x east, y north).
- **Ground truth**: camera poses from `gt_200hz.tum` and the extrinsics; the GNSS error added to
  every epoch, with the visible sky fraction (`<variant>.<receiver>.gnss.txt`); the IMU biases
  (`<variant>.imu1.bias.txt`).
- **Renderer**: 27 sequences were rendered on an NVIDIA GPU, the other 3 with Mesa's
  software OpenGL (llvmpipe); `<variant>.renderer.txt` says which. Both draw the same scene; images differ
  in rasterization details only.

## Semantic labels

Each point carries two `uint16` fields: `label`, the class of the surface its ray hit, and
`instance` (0 for extended surfaces such as roads, terrain, floors and walls). Mixed returns
are labeled `outlier`. Outdoor classes reuse the SemanticKITTI raw label ids; indoor ones start
at 100.

| id | class | id | class | id | class |
|---|---|---|---|---|---|
| 0 | unlabeled | 50 | building | 100 | floor |
| 1 | outlier | 51 | fence | 101 | ceiling |
| 10 | car | 52 | other-structure | 102 | wall |
| 20 | other-vehicle | 70 | vegetation | 103 | column |
| 40 | road | 71 | trunk | 104 | stairs |
| 44 | parking | 72 | terrain | 105 | table |
| 48 | sidewalk | 80 | pole | 106 | chair |
| 49 | other-ground | 81 | traffic-sign | 107 | shelf |
| | | 99 | other-object | 108 | other-furniture |
| | | | | 109 | goods |

## Files

Per sequence, under `<world>/<trajectory>/`:

| file | contents |
|---|---|
| `<variant>.rawlog` | MRPT rawlog (gzip): `CObservationPointCloud` (`lidar1`, a `CGenericPointsMap` with fields `x y z t ring label instance`; `sensorPose` = `lidar1` in `base_link`), `CObservationIMU` (`imu1`; `sensorPose` = `imu1` in `base_link`), `CObservationOdometry` (`odom`), in time order |
| `<variant>.gt.tum` | `base_link` ground truth at the sweep start times (10 Hz) |
| `<variant>.lidar1.gt.tum` | `lidar1` ground truth at the sweep start times |
| `<variant>.counts.json` | number of sweeps, points and IMU / odometry samples |
| `<variant>.gen.log` | generator command line and log |
| `<variant>.errors.json` | `real` variants only: the drawn parameters of the LiDAR error model |
| `gt_200hz.tum` | `base_link` ground truth at 200 Hz (the same for every variant) |
| `<variant>_Images.tar` | `os1_32_cam-real-rolling` only: the camera images (8-bit gray PNG), one uncompressed tar per sequence. Extract it next to the rawlog (`tar -xf`): the rawlog refers to `<variant>_Images/<camera>_<index>.png` |
| `<variant>.gt.yaml` | `os1_32_cam-real-rolling` only: every sensor's pose in `base_link`, camera intrinsics and distortion, rates and noise parameters, and the georeference |
| `<variant>.camchain.yaml`, `<variant>.imu0.yaml` | `os1_32_cam-real-rolling` only: Kalibr calibration of `cam0` to `cam2` (intrinsics, distortion, `T_cam_imu` to `imu1`) and of the IMU (noise densities), as `rawlog-to-euroc` writes them |
| `<variant>.<receiver>.gnss.txt` | `os1_32_cam-real-rolling` only: GNSS error ground truth per epoch: visible sky fraction, quality in effect or outage, and the ENU error added to the fix (total, correlated part, event offset) |
| `<variant>.imu1.bias.txt` | `os1_32_cam-real-rolling` only: IMU bias ground truth (gyroscope and accelerometer) at every sample |
| `<variant>.renderer.txt` | `os1_32_cam-real-rolling` only: the OpenGL renderer of its images |

Some odometry systems stamp a scan at its mid-sweep time: compare against the ground truth at
the estimate's own timestamps (e.g. interpolating `gt_200hz.tum`), not by nearest-stamp
association with the 10 Hz files.

Cameras: extract the images next to the rawlog, then export the cameras and the IMU to the
EuRoC / ASL layout read by most visual-inertial methods (ORB-SLAM3, Basalt, OpenVINS, VINS-Fusion)
with `rawlog-to-euroc` from [`tools/rawlog_tools`](https://github.com/MOLAorg/mvsim_lio_benchmark/tree/main/tools/rawlog_tools)
(`mav0/camN/data/<t_ns>.png`, `mav0/imu0/data.csv`, the ground truth at `imu0`, and the Kalibr files):

```bash
cd office/spins && tar -xf os1_32_cam-real-rolling_Images.tar
rawlog-to-euroc os1_32_cam-real-rolling.rawlog euroc_office_spins
```

GNSS fixes as text (`gnss_<receiver>.txt`: time, latitude, longitude, height, fix type, quality and
reported ENU sigmas): `rawlog-to-text --no-points os1_32_cam-real-rolling.rawlog OUT_DIR`.

Rawlogs can be read with [MRPT](https://github.com/MRPT/mrpt) (C++ or Python) and run directly
with [MOLA](https://github.com/MOLAorg/mola) (`mola-lo-cli-rawlog`).

### Plain-text copy

Every rawlog also exists as plain-text tables compressed with xz, under
`text/<world>/<trajectory>/<variant>/`: `lidar.txt.xz` (one point per line,
`t_ns x y z ring label instance`), `sweeps.txt.xz`, `imu.txt.xz`, `odometry.txt.xz`,
`extrinsics.yaml` and copies of the ground truth files. They need neither MRPT nor ROS:
[`text/mvsim_lio_text.py`](text/mvsim_lio_text.py) reads them with Python and NumPy only, and
[`text/README.md`](text/README.md) describes the format. Point coordinates are rounded to 1 mm.

## Using the data from ROS 2

`rawlog2rosbag` converts a sequence into a ROS 2 bag. It is part of
[mrpt_ros_bridge](https://github.com/MRPT/mrpt_ros_bridge) from release 4.2.0 on, with binary
packages for ROS 2 Humble, Jazzy, Lyrical and Rolling:

```bash
sudo apt install ros-${ROS_DISTRO}-rawlog2rosbag   # e.g. ros-jazzy-rawlog2rosbag
```

<details>
<summary>Build from source (until 4.2.0 reaches the apt repositories of your distribution)</summary>

```bash
cd ~/ros2_ws/src && git clone -b ros2 https://github.com/MRPT/mrpt_ros_bridge.git
cd ~/ros2_ws && colcon build --packages-up-to rawlog2rosbag && source install/setup.bash
```

</details>

Then, for one sequence (the ground truth is optional):

```bash
S=office/spins
rawlog2rosbag -i $S/os1_32-real-rolling.rawlog -o office_spins_os1_32-real-rolling \
  --gt-tum $S/gt_200hz.tum
```

| topic | type | contents |
|---|---|---|
| `/lidar1/points` | `sensor_msgs/PointCloud2` | one sweep per message (10 Hz), in the `lidar1` frame: `x y z t` (float32), `ring`, `label`, `instance` (uint16); `t` in seconds from the header stamp |
| `/imu1/imu` | `sensor_msgs/Imu` | 200 Hz angular velocity and specific force, in the `imu1` frame (no orientation) |
| `/odom/odom` | `nav_msgs/Odometry` | wheel odometry, `odom` to `base_link` (10 Hz) |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | `odom` to `base_link`; `base_link` to `lidar1` and `imu1` |
| `/ground_truth` | `nav_msgs/Odometry` | with `--gt-tum`: `base_link` in the `map` frame |

Stamps start at 100 s: play the bag with `ros2 bag play --clock` and run the nodes with
`use_sim_time:=true`.

## Limitations

- Geometry is made of what MVSim ray-traces exactly: boxes, walls, cylinders, spheres, wedges,
  planes and heightfields. Trees are trunks, branches and clusters of spheres; cars are boxes
  and wheels.
- No glass, intensity, multi-echo or reflections. The error model is geometric (no material
  model).
- The scenes are static.
- Cameras: fixed exposure (no auto exposure), no lens flare, no rolling shutter, no
  camera-IMU time offset. GNSS errors depend on the visible sky only (no multipath model).
- The IMU has white noise and bias random walk, but no initial bias, scale factor or axis
  misalignment. All sensors share one clock.

## License

[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/): you may share and adapt the data for
any purpose, including commercial use and model training, with attribution.

## Citation

If you use this dataset, please cite the paper
([arXiv:2611.35334](https://arxiv.org/abs/2611.35334)):

```bibtex
@misc{gomezespinosa2026mvsim,
  title         = {A Simulated {LiDAR}-Inertial Odometry Benchmark with Exact Trajectory and Map Ground Truth},
  author        = {G{\'o}mez-Espinosa, Ana and Torres-Moreno, Jos{\'e} Luis and Blanco-Claraco, Jos{\'e} Luis},
  year          = {2026},
  eprint        = {2611.35334},
  archivePrefix = {arXiv},
  primaryClass  = {cs.RO}
}
```

