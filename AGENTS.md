# AGENTS.md: context for automated agents

## What this repo is

World definitions, trajectories and scripts for a simulated LiDAR-inertial
benchmark rendered with MVSim's offline generator `mvsim-dataset-gen`. The
generated data is NOT in git; on the machine where it was made it lives in
`/mnt/datasets/mvsim_lio_benchmark/`.

## Pipeline

1. `worlds/<name>/world.py` (the source of truth) defines the geometry with
   `tools/mvsim_lio/world.py` (+ `props.py`) and the trajectories with
   `tools/mvsim_lio/traj.py` (waypoints `P`, `Stop`, `Spin`, per carrier).
   Every primitive gets a semantic class (`labels.py`) from a
   `with w.semantic(...)` context (props tag themselves, one instance per
   call); `build_worlds.py` prints UNLABELED if any primitive has none.
   `with w.gnss_transmission(share)` marks covers that let GNSS through
   (the greenhouse film: 0.7); needs MVSim with `<gnss_transmission>`.
2. `tools/build_worlds.py` writes `world.xml` (with textures, see below),
   `terrain.png` (worlds with an elevation map), `trajectories/<t>.tum` (20 Hz
   knots, the canonical trajectory), `stats.json` and `trajectories.png`, and
   runs a clearance check (prints COLLISION). Output is deterministic: check
   with md5sum after edits.
3. `tools/generate.py` densifies each trajectory to 2 kHz with a C2 spline
   (`densify.py`), then runs `mvsim-dataset-gen` per variant, choosing the
   sensor rig with `MVSIM_LIO_RIG=rigs/<rig>.rig.xml` (the world XML includes
   `$env{MVSIM_LIO_RIG}`). Seeds depend only on (world, trajectory).
   `--draw K` (K > 0) renders independent repetitions with new seeds and new
   `real` parameters (draw 0 is the release); `realnofp` is `real` without the
   beam footprint (divergence 0, hence no depth-edge mixed returns either). Both
   are for studies, not released.
   Noise levels: `clean`, `noisy` (2 cm Gaussian), `real` (the realistic
   LiDAR error model with the beam model and a detection range, parameters
   drawn per (world, trajectory, rig) from `REAL_ERROR_RANGES`, which bracket
   two real Ouster sensors, and written to `<variant>.errors.json`). The
   published set is `VARIANTS` (nine variants); other rigs are defined but not
   rendered.
   `--labels` adds the per-point `label`/`instance` fields (MRPT/mvsim#182);
   it does not change the points.
   Cameras and GNSS: the rig `os1_32_cam` is `os1_32` plus a gray stereo pair
   (752x480), a 190 deg Kannala-Brandt fisheye (640x640) and RTK and
   single-point GNSS receivers with sky visibility. Its error model draws are
   those of `os1_32` (`ERROR_MODEL_RIG`), so `os1_32_cam-real-rolling` has the
   LiDAR and IMU data of `os1_32-real-rolling` byte for byte (checked: extra
   sensors have their own noise streams). It needs MVSim with gray cameras
   (MRPT/mvsim#203) and, for walls above the ground, MRPT/mvsim#206 (older
   builds draw those walls without their doors and windows). Release `v3.2` rendered the
   stereo images again with MRPT/mrpt#1533 on an NVIDIA GPU (`renderer.txt`); do not mix
   renderers within a sequence. `--pack-images` moves each render's `<variant>_Images/`
   into one tar; jobs set `LP_NUM_THREADS` for Mesa's software renderer.
   Densified trajectories (`.work/*.dense.tum`) can differ in the last digit
   between numpy versions, and then LiDAR and IMU differ at the rounding
   level: render on another machine with the reference render's `.work`
   files, or fix the result with `replace-streams` (`tools/rawlog_tools`);
   check with `compare-rawlogs`.
4. `tools/screenshot.py`, `tools/validate_mola.py`, `tools/make_docs.py`
   (README tables between `<!-- BEGIN/END x -->` markers, per-world READMEs,
   `MANIFEST.tsv`, `SHA256SUMS`). Do not edit generated tables by hand.
5. `tools/map_export` (C++, `bench-map-export`): exact reference maps (clean
   sweeps at `gt_200hz.tum`) or maps implied by an estimated trajectory.
   `tools/make_banner.py` renders `docs/banner.{gif,mp4}` from such maps
   and the cam0 images of the camera variant.
6. `tools/rawlog_tools` (C++): `compare-rawlogs` (identical points of two
   renders, label histogram), `set-imu-pose` (in-place IMU pose fix),
   `replace-streams`/`splice-streams` (streams of another run of a sequence,
   e.g. new GNSS from a run with tiny images and few LiDAR rays) and
   `drop-streams` (a copy without some sensors' observations),
   `rawlog-summary` (streams, point fields, IMU slots, GNSS types as JSON) and
   `rawlog-to-euroc` (cameras and IMUs of a render to the EuRoC/ASL layout
   with Kalibr `camchain.yaml`/`imuN.yaml` from `<output>.gt.yaml`;
   `evaluation/vio/eval_vio.py` scores VIO estimates against its ground truth).
   Runners of GPL methods are kept out of this BSD repo: OpenVINS runs with
   `ov_euroc` (github.com/MOLAorg/ov_euroc, GPL-3.0: offline runner and
   `make_openvins_config.py`; dynamic initialization, since the sequences
   start from rest too gently for the static one), and ORB-SLAM3 with
   `orbslam3_euroc` (github.com/MOLAorg/orbslam3_euroc, GPL-3.0: ORB-SLAM3 patch,
   settings generator from the Kalibr files and runner). `rawlog-to-text` also
   writes one `gnss_<label>.txt` per GNSS receiver (position, solution type,
   reported ENU sigmas) and skips the points with `--no-points`.
   `tools/video` makes the per-sequence YouTube videos of the camera renders
   (`make_video.py`, 4K at 20 fps): cameras, IMU and GNSS plots, and two
   OpenGL panels from `bench-video-panels` (C++, links MVSim to load the
   world: a LiDAR chase view and the world seen by a following camera, both
   with a cutaway in worlds whose screenshots use one). See its README.
   `youtube_meta.py` writes the titles and descriptions to `videos.json`,
   whose URLs (filled in after uploading) become the video column of the
   sequence tables (`make_docs.py`, also in `hf/README.md`).
7. Hosting: the data is on the Hugging Face Hub, dataset `MOLAorg/MVSim-SLAM-Bench`.
   Its card is `hf/README.md` (keep it in sync with this README, including the
   data access notes for AI agents). `tools/hf_stage.py`
   builds a symlink tree of the `MANIFEST.tsv` files of some variants, the
   card and its banner, to upload with `hf upload ... --repo-type dataset`.
   The plain-text copy (`text/` on the Hub, format in `hf/text_README.md`,
   reader `tools/mvsim_lio_text.py`) is written by `tools/export_text.sh`
   (`rawlog-to-text`, xz -9, 1 mm) and uploaded by `tools/upload_text.sh`.
8. ROS 2 bags: `rawlog2rosbag` ships in mrpt_ros_bridge 4.2.0 (released 2026-11-23 for
   humble, jazzy, lyrical and rolling). The README and the card show `apt install` first and
   a collapsed source-build block: remove that block once `ros-<distro>-rawlog2rosbag` is in
   the apt repositories (expected by 2027-01).

Worlds of another tree (a private test set): `build_worlds.py`, `generate.py`,
`screenshot.py`, `light_flicker.py` and `check_imu.py` take `--root DIR` (its
`worlds/textures` must link to this repo's tiles). With `MVSIM_LIO_SEED_SALT`
set, `generate.py` salts the seeds and the `real` draws and passes the generator
a per-sequence noise key (`--noise-key-file`, needs MVSim with that option),
so that the noise cannot be found by trying the 32-bit seeds;
`--drop-labels odom` removes a stream after rendering (`drop-streams`). Unset,
everything is as before.

Changing a world or trajectory invalidates its data: regenerate with
`tools/generate.py --worlds <w> --trajs <t> --force` (a sequence whose rawlog
and `.gt.tum` exist is skipped unless its log shows an incomplete run), then
rerun the manifest. Always restrict `--force` with `--worlds`/`--trajs`.

## MVSim requirements

Build MVSim's `develop` (it has the three fixes below) in `~/ros2_ws`:
clone MRPT/mvsim into `~/ros2_ws/src/mvsim` and run
`colcon build --packages-select mvsim --cmake-args -DCMAKE_BUILD_TYPE=Release`
from `~/ros2_ws`. Never build the whole workspace there (other packages carry
local experimental patches). `tools/env.sh` sources `~/ros2_ws/install`, or
`$MVSIM_LIO_MVSIM_INSTALL` if set.

Data provenance (details in the README): the `real` variants (release v2,
2026-11-21, approved by the owner) are renders of MVSim develop at 8a45b9e1
(merge of MRPT/mvsim#185, the beam model and detection range; same tree as its
head 513fbd7f), with the v2 `REAL_ERROR_RANGES`. The Hub hosts only the
latest release (`v3.2`; older tags were deleted). Every other published file is a render of MVSim
2.1.0 (develop at 1ffefda4) plus #182 and #183, with labels; develop at
8a45b9e1 reproduces them byte for byte, as does `tools/generate.py` with the
first build. Earlier
builds: the first release (2026-11-04, 13 worlds), a pre-review worktree of
the three fixes below; the dog and nine stairwell files (2026-11-06), develop
at 7b203a52; `os1_32-real-*` (2026-11-11), develop at 5c7e3a86. The label
renders (2026-11-12/13/15) replaced `os1_32-real-*` only where identical
(all 60) and the other `os1_32` and `vlp16` variants in full. Files of the
first release changed at the float-rounding level (the review of #170 made
the trajectory interpolation use times relative to the first knot) and, in
the noisy variants, in the noise draws after a changed point count. The
in-place `imu1` `sensorPose` patch of 2026-11-12 is superseded. Do not
re-render published files without the owner's approval.

- MRPT/mvsim#170, exact timestamps for the IMU finite differences.
  `mrpt::Clock::fromDouble()` truncated times. `CPose3DInterpolator` resolves
  only about 2 us with absolute times, and the stencil times were inexact
  doubles. Through the 0.5 ms step this gave accelerometer errors of several
  m/s^2: a 2 m/s straight line read -9.5 +- 7.8 m/s^2. The PR stores knots
  relative to the first one and uses exact clock ticks.
- MRPT/mvsim#171 (stacked on #170), IMU kinematics at the IMU mounting pose.
  The IMU was simulated at the vehicle origin and in the vehicle axes,
  ignoring its `<pose_3d>`, so there were no lever-arm terms.
  `tools/check_imu.py` verifies a clean sequence against the trajectory
  spline at the IMU pose: errors are about 1e-5 m/s^2 on smooth motion, and
  a few mm/s^2 with gait bobbing.
- MRPT/mvsim#168, heightfield z bounds cached. The elevation-map ray cast
  scanned the whole matrix per ray, about 100x slower than real time on a
  400 x 400 grid. Output is unchanged (checked bit for bit).
- **Compatibility gates:** when code is gated by a header check, feature macro or version test (`__has_include`, `*_HAS_*`, `MRPT_VERSION >= ...`) only so it builds against dependency versions already released in the active ROS 2 distros, add it to "Compatibility gates" below (gate, dependency, first version with it, date). About once a month, check whether every active (non-EOL) ROS 2 distro ships that version (`ros/rosdistro` `<distro>/distribution.yaml`, then the binary sync); once all do, delete the fallback code and the entry.

## Road worlds and moving traffic

`open_highway` and `open_road` have `HOSTED = False` in their `world.py`:
`generate.py` renders them only when named with `--worlds`, and
`make_docs.py` lists them in the README's `extra_worlds` table and keeps them
out of the tables and totals of the hosted data. Their vehicles
(`tools/mvsim_lio/traffic.py`) are named blocks parked 40 m below the
terrain; a world with a `moving_blocks(traj, t, x)` function gets one
trajectory per block from `generate.py` (`--moving-block`, MRPT/mvsim#184,
in `develop` since 2026-11-14), derived from the car's own along-road
profile, so traffic stops and starts with it. `MVSIM_LIO_DATASET_GEN`
selects a generator other than the one in PATH. `open_highway` registers its
own carrier (`car_highway`, 30 m/s limit) in its `world.py`. The car rigs
`hdl64` and `os1_64_car` have the LiDAR at its height above the road on the
`car` carrier (`base_link` is 1.15 m above the ground): no hosted variant
uses them.
A `Terrain` with a `paint` function paints over its ground texture
(`terrain.png`, see Textures; `paint_road()` draws asphalt and lane lines).

## Textures (camera rendering only)

`tools/mvsim_lio/textures.py` maps each primitive's semantic class to a
texture family (`CLASS_TEXTURES`, per-world overrides in `THEMES`), so worlds
are never textured by hand. Planes get `<texture>` tags pointing to shared
tiles in `worlds/textures/` (relative to `world.xml`; a hash of the world
name and the element picks the variant). `tools/make_textures.py` writes the
tiles (procedural, fixed seeds, byte-deterministic with the same NumPy,
Pillow and zlib); they are committed: regenerate them only to change them,
then rebuild the worlds. Elevation maps get `terrain.png`, the bare ground
painted per world in world coordinates (no repetition; pixel size from
`ground_res()`, at most 4096 px per side), with the Terrain's `paint` on top.
Blocks get the tile of their class too (`Textures.block()`, white color, no
normal maps), and `BLOCK_CAPS` gives the top and bottom faces of boxes,
cylinders and prisms their own tiles (MRPT/mvsim#202): a ceiling below
floor and parking slabs, a roof on buildings.
Every tile and terrain also has a normal map (`<tile>_normal.png`,
`terrain_normal.png`; OpenGL convention, coarser than the albedo for large
tiles and terrains) made from a height map drawn with the same shapes (relief
in mm per shape, own random generator: the albedo does not depend on it).
The ray tracer ignores textures and normal maps (rawlogs are byte-identical
with and without them). Planes and blocks show their images upright and
unmirrored from outside (MRPT/mvsim#201), except bottom faces (horizontal
planes and block bottoms face +z, and are mapped as seen from above): ceiling
tiles are drawn as seen from below and stored flipped, with the relief
inverted (`make_tile()`). Walls use `cull_face` BACK. Text on walls, floors
and ceilings was checked in close renders. MVSim loads one copy of a tile per plane: keep wall
tiles small (GPU memory).

## Lighting (camera rendering only)

Each `world.py` sets the sun, `w.sun = (azimuth, elevation)` [deg] (azimuth
of the sun from +x, counterclockwise), and the ambient light `w.ambient`:
outdoors 30 to 45 deg and 0.35 (visible shadows), indoors 0.3 to 0.4.
`w.lamp()` adds a point light 10 cm under a ceiling, whose intensity fades
to zero at its `range` (no other attenuation: broad light), optionally with
a glowing panel; `w.lamp_panel()` adds a panel alone (decorative fixtures).
Panels are intangible blocks 1 cm under the ceiling with an emissive model
(`worlds/textures/lamp.obj`) that casts no shadows: the ray tracer skips
them, so cameras see a 1 cm thick panel that the LiDAR does not. Lights,
panels and the sun leave the LiDAR and IMU data unchanged.

MVSim renders each camera view with the sun and the 7 point/spot lights with
the smallest distance to the camera minus `range`. A lamp that enters or
leaves that set changes the brightness of what it lights at once (flicker,
bad for visual odometry). Layout rules:
- At most 7 broad lamps per building never switch: warehouse and greenhouse
  (6), parking garage (7 for its two covered levels), apartment building and
  stairwell (lamps only in the halls, corridors and stairs; the rooms get
  daylight through their windows).
- Stacked storeys: no lamps per room. The ceiling lamps of the storey below
  are closer to a low (dog) camera than its own, so hidden lamps take the 7
  lights and the rooms in view switch (up to the whole image).
- A long range wins slots: give it only to lamps every view must keep
  (office: two corridor lamps and the lobby lamp, 60 m). The office rooms
  have one lamp each, in line with their door: the other 4 lights go to the
  4 rooms whose doors are closest (doors face each other across the
  corridor in pairs).
- Lamps cast shadows where walls or slabs separate them from other spaces
  (rooms, storeys, garage levels): otherwise light goes through geometry.
  Cost: about 1.5 ms per 752 x 480 frame on a Quadro P620 (cube maps are
  cached while the set of lamps is stable). No shadows in single open
  spaces (warehouse, greenhouse, tunnel).
- Long views (tunnel): a lamp every 30 m with a 30 m range: the 7 in use
  span ~200 m and switches happen ~100 m ahead, where the tunnel is small.
`tools/light_flicker.py <world> <traj> --plan` counts switches along a
trajectory; without `--plan` it renders a stretch and measures the jump of
every switch (the same pose rendered with the previous frame's lamps) and
the light missing from the lamps that are off. Blocks always cast shadows
(`cast_shadows` only applies to `<visual>` models), so the greenhouse roof
(ramps) keeps the sun out: its ambient light stands for the daylight.

Cylinders and spheres are drawn with `vertex_count` from their radius
(`world.sides()`: chord deviation r (1 - cos(pi/N)) at most 2 mm, 16 to 128
sides). The ray tracer uses the exact shapes and ignores it. Spheres use
4 mm (`SPHERE_TOL`, GPU cost): at 2 mm the forest's 57k spheres were 103 M
triangles and a 752 x 480 camera frame took 1.7 s on a Quadro P620.

## Carriers and stairs

`traj.PLATFORMS` defines the carriers (`car`, `ugv`, `legged`, `handheld`,
`dog`). The `dog` (quadruped robot) uses a time-based trot (`traj.DOG_TROT`:
2 Hz cycle, 4 Hz body bounce, roll/pitch/yaw oscillations, plus a bounce and
pitch per tread on stairs) instead of the distance-based gait of the others.
Its gait rotations pivot about a point 0.45 m above `base_link` (the body
center, where the IMU is): rotating about `base_link` on the ground gave the
IMU ~7 m/s^2 of spurious lever-arm acceleration. Its trajectories are
committed with `knot_hz=50`: with 20 Hz knots the cubic
spline would distort the 4 Hz bounce. Set `pitch_scale` (0.85 for the dog,
0.2 for an upright handheld rig) to choose how much the body pitches with
the stairs. Stairs are `props.stairs_flight()` boxes (with a `thickness`, so
the flights above leave headroom); the spiral in `stair_course` is built
directly from yawed boxes around a column. Paths on stairs use explicit z
(`explicit_z=True`) with waypoints at the first and last tread of each
flight; put the stair speed limit (`P(..., v=...)`) on a point that is kept
when lists are concatenated with `[1:]`.

The planar `odom` stream (CObservationOdometry) is derived from the ground
truth for every carrier; it is meaningless for legged, dog and handheld
sequences, and its label collides with MOLA's own `odom` frame in the
smoother (fixed in mola_state_estimation#102). Both MOLA estimators fuse it by
default (`do_process_odometry_labels_re` is `.*`), including the simple one that
validate_mola.py runs, so its table is not LiDAR-only (tunnels depend on it).
Exclude it (`"^$"`) on non-wheeled carriers and for LiDAR(-inertial)
comparisons: fused, it bends the estimate (forest trail_loop global shutter
388 vs 102 mm with the smoother).

## Gotchas found

- `mvsim-dataset-gen` ray-traces only analytic geometry. `<visual>` meshes are
  ignored (a block without `<geometry>` becomes its bounding prism), and
  `intangible` blocks are skipped entirely (the docs say 3D LiDARs see them;
  this generator does not).
- Boxes are ray-traced as vertical prisms: pitch/roll of a box are ignored by
  the ray tracer but not by the visual model. Never tilt boxes; use ramps
  (wedges, full 6-DoF pose) for slopes. A ramp with roll = pi is an inverted
  wedge: its sloped face looks down (greenhouse roofs seen from inside).
- A box's pose is its corner, and yaw rotates about that corner:
  `World.box()` takes the center and converts.
- MVSim replaces a block's z with the terrain height under it unless the
  block has `<skip_elevation_adjust/>` (put in every block class here, with
  `<static>true</static>`).
- Elevation maps: matrix rows run along X. Use `<elevation_data_matrix>`
  (exact); elevation images are 8-bit (terracing).
- `mvsim-dataset-gen` interpolates trajectories linearly and differentiates
  them with a step of IMU period / 10: knots must be spaced by a divisor of
  that step (hence 2 kHz dense files), or accelerations are wrong.
- Write trajectories with full precision: positions rounded to 1e-7 m in the
  dense file gave +-0.4 m/s^2 of accelerometer error (second differences over
  0.5 ms). densify.py writes 12 decimals.
- Path reversals inside one run of `P` points make a cusp with a huge yaw
  rate: put a `Stop()` there (the builder then turns in place). Check
  `yawrate_max_deg` in `stats.json` after editing a trajectory.
- The clearance check skips footprints marked `drivable` (ramps, steps,
  slabs) and knows wall openings, but does not check vertical clearance.
- MOLA stamps rolling-shutter scans at mid-sweep (+0.05 s): score against the
  ground truth interpolated at the estimate timestamps (validate_mola.py does
  it from the trajectory spline), never by nearest 10 Hz stamp.
- Screenshots: `mvsim launch --headless` with a one-frame `<video_recording>`
  (PNG pattern) passed as the rig include. Indoor views use `cut_z` cutaways
  (`World.to_xml(cut_z=...)`), which only affect the screenshot. Render them
  with the MVSim build used for the data: an older build draws blocks without
  their textures, and says nothing.
- Rendering a world in `mvsim launch` steps Box2D: thousands of blocks are
  fine because they are static.

## Validation

`tools/validate_mola.py --variant <v>` runs `mola-lo-cli-rawlog` (labels
`lidar1`/`imu1`; the default pipeline de-skews with a constant-velocity model
and uses the accelerometer for gravity) and writes
`/mnt/datasets/mvsim_lio_benchmark/validation/summary.json`, which
`make_docs.py` turns into the README table. Clean global-shutter runs of the
structured worlds give mm to cm errors; large errors in open_field, tunnel
(UGV) and campus persist with clean data (scene degeneracy, not data bugs).

## Machine notes

Shared server, also used for pinned benchmark sweeps: use `nice -n 10` and at
most 16 cores (`--jobs 2 --cores-per-job 8 --first-core 72`), check `uptime`
first, and keep scratch files in a private subdirectory. Each mvsim-dataset-gen
job runs at about 2.3 to 6.7x real time with 8 threads (indoor worlds, where
every ray hits, are the slowest; the dog worlds ran at about 3x under load).
The first release (130 sequences) took about 40 minutes on 40 cores; the 20
dog sequences about 30 minutes on 16 cores. `make_docs.py --manifest` hashes
all 109 GB in a few minutes.

## Compatibility gates

None.
