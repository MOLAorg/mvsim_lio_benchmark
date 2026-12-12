# rawlog tools

Small C++ tools for checking, maintaining and exporting the rawlogs.

- `compare-rawlogs A.rawlog B.rawlog`: compares the LiDAR sweeps of two
  renders of the same sequence (point positions, per-point `t` and `ring`)
  and prints the label histogram of `B`. Exit code 0 only if both have the
  same sweeps with identical points. Used to check that a labeled re-render
  has the same points as the released file.
- `set-imu-pose IN.rawlog OUT.rawlog x y z yaw pitch roll` (meters,
  degrees): copies a rawlog, setting the `sensorPose` of every IMU
  observation. Every other object is copied unchanged. It gave the `imu1`
  observations of the files rendered before MRPT/mvsim#183 their mounting
  pose (`0.05 -0.03 0.45 0 0 0`); the result is byte-identical to a render
  with the fixed generator.
- `replace-streams REF.rawlog IN.rawlog OUT.rawlog`: copies `IN`, taking
  each observation that `REF` also has (same class, sensor label and stamp,
  in order) from `REF`. It gives a render with extra sensors the exact LiDAR,
  IMU and odometry data of the render it extends, when the two differ at the
  float rounding level (trajectories densified with different numerical
  libraries). Fails unless every object of `REF` was used.
- `splice-streams REF.rawlog IN.rawlog OUT.rawlog LABEL...`: copies `IN`,
  taking the observations of the sensors `LABEL...` from `REF`, another run
  of the same sequence, e.g. the GNSS of a run with a newer model. `REF` must
  have the same sensors (cheaper ones are fine: fewer LiDAR rays, smaller
  images), as the order of the streams at equal stamps depends on all of
  them; every other observation of `IN` must match one of `REF` (same class,
  sensor label and stamp, in order). Splicing a sequence's own GNSS back
  gives a byte-identical rawlog.

- `drop-streams IN.rawlog OUT.rawlog LABEL...`: copies `IN` without the
  observations of the sensors `LABEL...`; every other object is copied
  unchanged (with no match, the output is identical to the input).
  `generate.py --drop-labels` runs it.

- `rawlog-summary IN.rawlog`: prints as JSON the observation count per sensor
  label and class, any other object classes, and per label the point fields,
  IMU data slots and GNSS message types: for checks of what a release holds.

- `rawlog-to-text [--no-points] IN.rawlog OUT_DIR [COMPRESS_CMD [EXT]]`:
  exports a rawlog to the plain-text tables of the Hub copy (`lidar.txt`,
  `sweeps.txt`, `imu.txt`, `odometry.txt`, `extrinsics.yaml`; format in
  `hf/text_README.md`), piping `lidar.txt` through `COMPRESS_CMD` if given.
  `--no-points` skips `lidar.txt`. `tools/export_text.sh` runs it on every
  published rawlog. Renders with GNSS receivers also get one table per
  receiver, `gnss_<label>.txt` (`<label>.txt` if the label starts with
  `gnss`, e.g. `gnss_rtk.txt`), one line per epoch with a solution (outages
  have none):

  ```text
  # stamp_s lat_deg lon_deg height_m fix quality sigma_e sigma_n sigma_u
  100.0000000 36.9999740672 -2.5037085252 50.8756 rtk_fixed 4 0.0111803399 0.0111803399 0.0223606798
  ```

  Position of the antenna from the NMEA GGA message (`height_m`: its altitude
  field, the WGS84 ellipsoidal height in MVSim renders); `fix`: solution type
  as MVSim names it (`no_fix`, `single`, `dgps`, `rtk_float`, `rtk_fixed`);
  `quality`: the GGA fix quality (0, 1, 2, 4, 5); `sigma_e/n/u`: square roots
  of the diagonal of the reported ENU covariance [m] (MVSim reports a diagonal
  one, of its white plus correlated error).

- `rawlog-to-euroc [--gray] [--threads N] [--calib-only] IN.rawlog OUT_DIR`: exports the
  cameras and IMUs of a render with cameras to the EuRoC / ASL layout read by
  most VIO methods (ORB-SLAM3, Basalt, OpenVINS): `mav0/camN/data/<t_ns>.png`
  and `data.csv`,
  `mav0/imuN/data.csv`, `sensor.yaml` files, and
  `mav0/state_groundtruth_estimate0/data.csv` (pose of `imu0`, from the vehicle
  ground truth). From `IN.gt.yaml` it writes the Kalibr files `camchain.yaml`
  (intrinsics, `radtan` for MVSim's `plumb_bob` and `none`, `equidistant` for
  `kannala_brandt`, `T_cam_imu` of the optical frame, `T_cn_cnm1`,
  `timeshift_cam_imu` from the clock offsets) and `imuN.yaml` (noise
  densities: the per-sample white noise std times `sqrt(1/rate)`; the bias
  random walk as is). Sensors are numbered by sorted label. Stamps are
  integer ns (no floating-point rounding). `--gray` writes 8-bit grayscale
  PNGs; otherwise the PNGs are copied.

Build (needs MRPT, e.g. from `source tools/env.sh`):

```bash
cmake -S tools/rawlog_tools -B build/rawlog_tools -DCMAKE_BUILD_TYPE=Release
cmake --build build/rawlog_tools
build/rawlog_tools/compare-rawlogs a.rawlog b.rawlog
```
