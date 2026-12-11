<h1 align="center">MVSim-SLAM-Bench</h1>

<p align="center"><b>A simulated LiDAR, visual, inertial and GNSS benchmark with exact ground truth</b><br>
15 worlds · 30 trajectories · 20.1 km · 10 sensor variants · 27 billion labeled points · 532 thousand camera images<br>
<i>Formerly MVSim-LIO.</i></p>

<p align="center">
  <a href="https://huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench"><img alt="Dataset on Hugging Face" src="https://img.shields.io/badge/%F0%9F%A4%97%20Hugging%20Face-MOLAorg%2FMVSim--SLAM--Bench-ffd21e"></a>
  <a href="https://huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench/tree/v3.2"><img alt="Data release v3.2" src="https://img.shields.io/badge/data%20release-v3.2-2a78d6"></a>
  <img alt="Size: 452 GB of rawlogs and images and 101 GB of plain text" src="https://img.shields.io/badge/size-452%20GB%20rawlog%20%2B%20101%20GB%20text-5e5d59">
  <a href="DATA_LICENSE.md"><img alt="Data license: CC BY 4.0" src="https://img.shields.io/badge/data-CC%20BY%204.0-1baf7a"></a>
  <a href="LICENSE"><img alt="Code license: BSD-3-Clause" src="https://img.shields.io/badge/code-BSD--3--Clause-1baf7a"></a>
  <a href="https://www.youtube.com/playlist?list=PLOGa9iu7vgXI"><img alt="Videos on YouTube" src="https://img.shields.io/badge/YouTube-30%20sequence%20videos-ff0000"></a>
  <a href="https://github.com/MRPT/mvsim"><img alt="Rendered with MVSim" src="https://img.shields.io/badge/rendered%20with-MVSim-eb6834"></a>
</p>

<p align="center">
  <a href="#get-the-data"><b>Get the data</b></a> ·
  <a href="https://huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench">Hugging Face</a> ·
  <a href="https://www.youtube.com/playlist?list=PLOGa9iu7vgXI">Videos</a> ·
  <a href="#for-ai-agents-and-scripts">For AI agents</a> ·
  <a href="#files">File format</a> ·
  <a href="#using-the-data-from-ros-2">ROS 2</a> ·
  <a href="evaluation/">Evaluation code</a> ·
  <a href="#how-to-regenerate">Regenerate</a>
</p>

<p align="center"><img src="docs/banner.gif" width="100%" alt="Exact ground-truth maps and trajectories of six of the worlds, with the camera view"></p>

<p align="center"><sub>Exact maps (noise-free sweeps at the true poses) revealed along the ground-truth trajectory, with the field of view of the left stereo camera at the sensor; right: that camera at the same instant, and the MVSim world. <a href="docs/banner.mp4">MP4 version</a>.</sub></p>

A simulated LiDAR-inertial benchmark: 15 [MVSim](https://github.com/MRPT/mvsim)
worlds, 30 predefined 6-DoF trajectories (20.1 km, 148 minutes) of five
carriers, and the scripts that render them to MRPT `.rawlog` datasets
(rotating 3D LiDAR with per-point timestamps, 200 Hz IMU, wheel odometry) with
exact ground truth. A tenth variant adds a stereo pair, a fisheye camera and
two GNSS receivers (RTK and single point) to the realistic OS1-32 one, with
the same LiDAR and IMU data.

- **Exact ground truth**: the trajectory is the simulator's input (a C2
  spline you can evaluate at any time), and the map is the world's analytic
  geometry. No GNSS/INS, total station or TLS registration error, no
  extrinsic calibration or time synchronization error.
- **Paired variants**: every trajectory is rendered with global and rolling
  shutter, and with three noise levels (noise-free, Gaussian, and a
  realistic LiDAR error model), sharing the same random seeds, so that each
  factor can be studied on its own.
- **Realistic sensor errors**: range noise growing with range, a beam model
  (footprint spread on oblique surfaces, mixed returns at depth edges),
  dropouts of weak returns at long range and grazing incidence, and per-beam
  calibration errors, with parameters drawn per sequence from ranges that
  bracket two real Ouster sensors; MEMS-grade IMU noise with bias random walk.
- **Cameras and GNSS**: gray stereo (752x480) and 190 deg fisheye (640x640)
  cameras at 20 Hz with motion blur, vignetting and noise, rendered from
  textured worlds; GNSS fixes whose quality and outages follow the sky the
  antenna sees (no fix indoors or in the tunnel). Exact calibration, and the
  GNSS errors and IMU biases as ground truth.

Uses:

1. Evaluation of LiDAR, LiDAR-inertial, visual-inertial, LiDAR-visual-inertial
   and GNSS-aided odometry and SLAM frameworks, on
   scenes that range from well constrained (streets, campus) to degenerate
   (tunnel, open field, greenhouse aisles), with controlled sensor noise and
   motion distortion.
2. Training data for learning-based methods (e.g. registration covariance
   models), with ground truth free of any error and geometry that covers
   walls, ceilings, stairs, ramps, terrain, vegetation, cars, racks and
   repetitive structure.

Every sequence is fully reproducible: worlds, trajectories and sensor
parameters are pinned in this repository, and the noise uses fixed seeds.

## Get the data

> [!TIP]
> The data is on the Hugging Face Hub: **[MOLAorg/MVSim-SLAM-Bench](https://huggingface.co/datasets/MOLAorg/MVSim-SLAM-Bench)**,
> public, no account needed. Pin the release **`v3.2`** for reproducible results.

With the `hf` CLI (`pip install -U huggingface_hub`):

```bash
# One variant (realistic errors, OS1-32, rolling shutter) of all 30 sequences, with the 200 Hz ground truth (26 GB):
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --revision v3.2 --local-dir mvsim_lio \
  --include "*/*/os1_32-real-rolling.*" --include "*/*/gt_200hz.tum"
# One sequence, all its variants (8.7 GB):
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --revision v3.2 --local-dir mvsim_lio --include "office/spins/*"
# The cameras and GNSS of one sequence (rawlog, images, calibration, ground truth; 3.3 GB):
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --revision v3.2 --local-dir mvsim_lio \
  --include "office/spins/os1_32_cam-real-rolling*" --include "office/spins/gt_200hz.tum"
# Everything but the plain-text copy (452 GB):
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --revision v3.2 --local-dir mvsim_lio --exclude "text/*"
# The plain-text copy of one variant, with its NumPy-only reader (no MRPT or ROS needed):
hf download MOLAorg/MVSim-SLAM-Bench --repo-type dataset --revision v3.2 --local-dir mvsim_lio \
  --include "text/*/*/os1_32-real-rolling/*" --include "text/*/*/gt_200hz.tum.xz" \
  --include "text/README.md" --include "text/mvsim_lio_text.py"
# Check what you downloaded:
hf download MOLAorg/MVSim-SLAM-Bench SHA256SUMS --repo-type dataset --revision v3.2 --local-dir mvsim_lio
(cd mvsim_lio && sha256sum -c --ignore-missing SHA256SUMS)
```

### For AI agents and scripts

- Repository `MOLAorg/MVSim-SLAM-Bench`, repo type `dataset`, revision `v3.2`; public, no token needed.
- Read `MANIFEST.tsv` first (columns `path`, `bytes`, `sha256`; one row per rawlog, ground truth
  and metadata file) and select files from it rather than listing the repository.
- Paths: `<world>/<trajectory>/<variant>.{rawlog,gt.tum,lidar1.gt.tum,gen.log,counts.json}`,
  `<variant>.errors.json` for the `real` variants, `<world>/<trajectory>/gt_200hz.tum`, and the
  plain-text copy under `text/<world>/<trajectory>/<variant>/`. The camera variant adds
  `os1_32_cam-real-rolling_Images.tar` and `os1_32_cam-real-rolling.{gt.yaml,camchain.yaml,imu0.yaml,gnss_rtk.gnss.txt,gnss_spp.gnss.txt,imu1.bias.txt,renderer.txt}`.
- Variants: `os1_32-{clean,noisy,real}-{global,rolling}`, `os1_64-{noisy,real}-rolling`,
  `vlp16-noisy-rolling`, and `os1_32_cam-real-rolling` (cameras and GNSS). Sequences: the 30 `<world>/<trajectory>`
  pairs of [Sequences](#sequences).
- Without MRPT or ROS, read the plain-text copy with `text/mvsim_lio_text.py` (Python and NumPy).

```python
from huggingface_hub import hf_hub_download, snapshot_download

manifest = hf_hub_download("MOLAorg/MVSim-SLAM-Bench", "MANIFEST.tsv", repo_type="dataset", revision="v3.2")
root = snapshot_download("MOLAorg/MVSim-SLAM-Bench", repo_type="dataset", revision="v3.2", local_dir="mvsim_lio",
                         allow_patterns=["office/spins/os1_32-real-rolling.*", "office/spins/gt_200hz.tum"])
```

## The dataset in numbers

<!-- BEGIN totals -->
| | |
|---|---|
| worlds | 15 |
| trajectories | 30, of 5 carriers (car, dog, handheld, legged, ugv) |
| trajectory length | 20.1 km (2.46 h) per variant |
| sensor variants | 10 |
| rendered sequences | 300 (201 km, 24.6 h of sensor data) |
| LiDAR sweeps | 886.69 thousand |
| LiDAR points | 27.51 billion |
| IMU samples | 17.73 million |
| camera images | 531.78 thousand (`os1_32_cam-real-rolling`) |
| GNSS epochs | 133.01 thousand |
| data size | 452.4 GB |

Per variant:

| variant | sequences | LiDAR sweeps | LiDAR points | points per sweep | IMU samples |
|---|---|---|---|---|---|
| `os1_32-clean-global` | 30 | 88,669 | 2.32 billion | 26,118 | 1,772,920 |
| `os1_32-clean-rolling` | 30 | 88,669 | 2.32 billion | 26,118 | 1,772,920 |
| `os1_32-noisy-global` | 30 | 88,669 | 2.32 billion | 26,116 | 1,772,920 |
| `os1_32-noisy-rolling` | 30 | 88,669 | 2.32 billion | 26,116 | 1,772,920 |
| `os1_32-real-global` | 30 | 88,669 | 2.30 billion | 25,936 | 1,772,920 |
| `os1_32-real-rolling` | 30 | 88,669 | 2.30 billion | 25,936 | 1,772,920 |
| `vlp16-noisy-rolling` | 30 | 88,669 | 2.11 billion | 23,825 | 1,772,920 |
| `os1_32_cam-real-rolling` | 30 | 88,669 | 2.30 billion | 25,936 | 1,772,920 |
| `os1_64-noisy-rolling` | 30 | 88,669 | 4.63 billion | 52,249 | 1,772,920 |
| `os1_64-real-rolling` | 30 | 88,669 | 4.60 billion | 51,891 | 1,772,920 |
<!-- END totals -->

## Worlds

<!-- BEGIN worlds -->
| world | geometry and what it stresses | size | trajectories (carrier, duration) |
|---|---|---|---|
| [apartment_building](worlds/apartment_building/README.md) | A newly built three-storey apartment building (20 x 14 m, 3.0 m floor to floor, 2.75 m ceilings) with a dog-leg stair (two flights of 9 steps, 16.7 cm risers, 28 cm treads, a half landing and a central wall) in a central core, and two empty apartments per floor (living room, corridor, two bedrooms, kitchen, bathroom): bare walls, floors, ceilings, door and window openings, no furniture. Stresses stairs for a legged robot, identical floors (vertical ambiguity), small bare rooms with short ranges and door transitions. | 44 x 34 m | `dog_floors` (dog, 7:32, 273 m)<br>`dog_stairs` (dog, 3:21, 121 m) |
| [campus](worlds/campus/README.md) | A 500 x 400 m university campus on gently rolling ground (+-3 m): nine buildings (one with a courtyard, a 25 m tower), a central plaza with a fountain and benches, a tree-lined ring road with lamp posts, about 300 trees (most in a park), a car park, and a fenced sports field with goals and bleachers. Mixed structure and vegetation at large scale; long sequences with loops. | 500 x 400 m | `long_tour` (ugv, 15:13, 1796 m)<br>`ring_drive` (car, 6:19, 2792 m) |
| [forest](worlds/forest/README.md) | 200 x 200 m of hilly woodland (+-5 m, slopes up to 25%) with about 1350 trees (porous sphere-cluster crowns, branches, some conifers), bushes and fallen logs. Two cleared trails. Stresses unstructured, vegetation-like clutter with few planar surfaces, plus pitch/roll on slopes. | 200 x 200 m | `trail_loop` (legged, 5:40, 425 m)<br>`crossing` (ugv, 2:17, 195 m) |
| [greenhouse](worlds/greenhouse/README.md) | A 96 x 40 m multi-span plastic greenhouse (5 spans of 8 m, gutters at 4.5 m, gable roofs up to 5.8 m seen from inside), a post grid every 4 m, trusses, and long crop rows: porous tomato-like hedges in three spans and benches with pots in two. Repetitive along the 87 m aisles, where every section looks the same; indoor with a sloped ceiling. | 110 x 52 m | `aisles` (ugv, 6:07, 414 m)<br>`walk` (handheld, 4:14, 265 m) |
| [office](worlds/office/README.md) | One office floor, 60 x 30 m with a 2.8 m ceiling: a 50 m long, 2.2 m wide corridor, 16 rooms behind 1.2 m doors (desks with legs, chairs, shelves, a meeting room), an open lobby with columns, and windows to an outside with a few trees and cars. Stresses the long-corridor degeneracy, very short ranges in rooms, door transitions and fast in-place rotations. | 80 x 50 m | `walk` (handheld, 3:53, 226 m)<br>`spins` (ugv, 2:39, 120 m) |
| [open_field](worlds/open_field/README.md) | 400 x 400 m of gently rolling grassland (+-4 m) with very few features: a dozen poles, a fence line, three lone trees, hay bales and a small shed. Stresses horizontal degeneracy: the ground constrains z, roll and pitch, but x, y and yaw rest on a handful of distant objects. | 400 x 400 m | `lap` (ugv, 6:33, 769 m)<br>`zigzag` (ugv, 4:42, 702 m) |
| [orchard](worlds/orchard/README.md) | 23 rows x 31 fruit trees (5 m between rows, 4 m within a row) on a gently sloped field (3%; ~4% of the trees missing), with trellis posts, a perimeter farm track, a hedge, a fence, a shed and a water tank. Highly repetitive along and across the rows (aliasing); the LiDAR sees trunks under the crowns. | 170 x 150 m | `rows` (ugv, 7:53, 696 m)<br>`headland` (ugv, 3:41, 525 m) |
| [parking_garage](worlds/parking_garage/README.md) | A three-level parking structure (64 x 40 m, levels at 0, 3.2 and 6.4 m, 2.9 m clearance) linked by two 20 m ramps (16% grade), with a column grid, parapets, an open roof level, ~60% occupied bays, and a few buildings and trees around it. Stresses multi-level geometry with ceilings, ramps (pitch), repetitive columns, and vertical drift between floors. | 120 x 90 m | `walk_down` (handheld, 4:01, 315 m)<br>`up_down` (car, 2:51, 565 m) |
| [parking_lot](worlds/parking_lot/README.md) | A 160 x 120 m open-air parking lot in front of a 120 m long supermarket: five double rows of perpendicular bays (~70% occupied by cars of four sizes), curbed end islands with trees, tall light poles, cart corrals, hedges and a fence. Repetitive rows of similar cars; large open aisles. | 160 x 127 m | `search` (car, 3:42, 934 m)<br>`ugv_loop` (ugv, 5:10, 569 m) |
| [rough_terrain](worlds/rough_terrain/README.md) | 260 x 260 m of steep, bumpy hills and valleys (+-10 m, slopes up to 26 deg, with 0.6 m bumps) with two craters, ~400 boulders of 0.3-1.6 m and a few dead trees. Stresses large, fast-changing pitch and roll, and a scene made almost only of terrain and rocks (no planes or poles). | 260 x 260 m | `hill_loop` (ugv, 6:58, 623 m)<br>`traverse_fast` (ugv, 1:57, 329 m) |
| [stair_course](worlds/stair_course/README.md) | An urban courtyard (60 x 50 m, facades all around) with two stair types for a legged robot: a straight, 2 m wide outdoor flight of 14 steps (17 cm risers, 30 cm treads) up to a 2.38 m terrace with parapets, and a spiral stair (20 steps of 18 cm, one full turn around a central column, floating treads and railing posts) from the terrace up to a 6 m platform on columns. Stresses straight and helical stair climbing and descending, with large, continuous yaw on the spiral. | 64 x 54 m | `dog_course` (dog, 2:40, 110 m) |
| [stairwell](worlds/stairwell/README.md) | A three-storey building (30 x 16 m, 3.5 m floor to floor) with a U-shaped stairwell (two flights of 10 steps, 17.5 cm risers, 28 cm treads, 32 deg, per storey, plus mid landings), a corridor and furnished rooms on each floor, slabs with ceilings, and windows. Stresses stairs (fast z changes with large pitch for a legged carrier), narrow spaces, ceilings and multi-floor ambiguity (identical floor layouts). | 50 x 32 m | `dog_floors` (dog, 3:49, 163 m)<br>`legged_floors` (legged, 4:48, 207 m)<br>`handheld_stairs` (handheld, 2:40, 118 m) |
| [tunnel](worlds/tunnel/README.md) | A 735 m road tunnel (straight, a 300 m radius 45 deg bend, straight), 10 m wide and 6.5 m high with a stepped arch, raised walkways, lamps every 10 m, signs every 100 m, emergency niches every 150 m and jet fan pairs every 200 m, with portals and a turnaround area outside. The classic degenerate case: almost nothing constrains motion along the axis. | 834 x 440 m | `car_through` (car, 2:28, 1782 m)<br>`ugv_inspection` (ugv, 5:28, 798 m) |
| [urban_street](worlds/urban_street/README.md) | A 3 x 3 grid of city blocks (~370 x 370 m) with 16 m wide streets, raised sidewalks with curbs, buildings 8-45 m tall with facade relief, a courtyard block, a park block, parked cars, street trees, lamp posts, benches, bins, bus stops, sign posts and traffic lights. Well-constrained, structured scene; the car route revisits streets (loops). | 370 x 370 m | `car_loops` (car, 5:48, 2935 m)<br>`pedestrian` (handheld, 8:23, 671 m) |
| [warehouse](worlds/warehouse/README.md) | A 90 x 60 m logistics hall, 10 m high with a ceiling and roof trusses, six double rows of 8 m pallet racks (5 levels, randomly filled) separated by 3.6 m aisles, loading docks with door openings, staging areas with pallets and an office cabin. Indoor and repetitive: the aisles look alike, with long, nearly identical views along them. | 110 x 80 m | `aisles` (ugv, 3:38, 410 m)<br>`walk` (handheld, 3:20, 260 m) |
<!-- END worlds -->

### Road worlds with moving traffic (definitions only)

Two more worlds are defined in this repository but their data is not part of
the hosted set, and they are left out of the tables and totals below. They
are roads driven at 9-25 m/s where little or nothing constrains the motion
along the road, with other vehicles that move: vehicles ahead of and behind
the car that stop and start with it, queues or faster and slower streams in
the lanes beside it, and oncoming vehicles (`tools/mvsim_lio/traffic.py`).
A vehicle that keeps its place near the sensor makes LiDAR-only odometry
under-estimate the distance traveled, or stall. Render them with
`tools/generate.py --worlds open_highway,open_road` (any variant); this needs
an MVSim whose `mvsim-dataset-gen` has `--moving-block` (MRPT/mvsim#184).
The car rigs `hdl64` and `os1_64_car` have the LiDAR at 1.7 to 1.8 m above the road.

<!-- BEGIN extra_worlds -->
| world | geometry and what it stresses | size | trajectories (carrier, duration) |
|---|---|---|---|
| [open_highway](worlds/open_highway/README.md) | 7 km of divided highway at 14-25 m/s. Ordinary stretches (median barrier, reflector posts, lamp posts, sign gantries, overpasses, trees, buildings, gentle bends) alternate with stretches whose only geometry is invariant along the road, as on a long bridge or between noise walls: flat deck, continuous barriers or walls, nothing else in range. Along-track motion is unobservable there and LiDAR odometry under-estimates the distance traveled. The first 4.2 km are for training trajectories; the last 2.6 km, with other kinds of invariant stretch, for a held-out one. Every trajectory but one has moving traffic: vehicles ahead of and behind the car that stop and start with it, the two lanes beside it as queues or as faster and slower streams, and oncoming vehicles on the other carriageway. A vehicle that keeps its place near the car stalls LiDAR odometry that has no other motion source, in the ordinary stretches too. | 7120 x 260 m | `cruise_25` (car_highway, 3:20, 4210 m)<br>`varied_18` (car_highway, 4:13, 4210 m)<br>`jam_14` (car_highway, 6:25, 4210 m)<br>`empty_14` (car_highway, 3:34, 1805 m)<br>`bridge_start_20` (car_highway, 2:58, 3177 m)<br>`walls_start_14` (car_highway, 2:03, 1503 m)<br>`heldout_21` (car_highway, 2:29, 2608 m)<br>`heldout_start_17` (car_highway, 1:58, 1705 m) |
| [open_road](worlds/open_road/README.md) | A 1.8 km two-lane road through open farmland at 9-14 m/s, with little beside it: reflector posts every 30 m, utility poles, two guardrail stretches, and lone trees, sheds, hedges and billboards far apart. The ground constrains z, roll and pitch, but along-track motion rests on a handful of posts and distant objects: the weak along-track constraint of real open roads. A farmyard at the start gives the first 100 m more structure. Sparse moving traffic, except in one sequence: a vehicle ahead and behind in the car's lane and oncoming vehicles. | 1920 x 280 m | `drive_fast` (car, 2:28, 1819 m)<br>`drive_slow` (car, 3:34, 1819 m)<br>`drive_empty` (car, 2:28, 1819 m) |
<!-- END extra_worlds -->

Screenshots are rendered by MVSim itself (`tools/screenshot.py`); indoor
worlds are shown as cutaways without their roofs or ceilings, which the
datasets do have. The plots show the top view of every primitive and the
trajectories (circle: start), and the height of `base_link` over time.

For camera simulation, floors, walls, ceilings, roads and terrains carry
procedural textures chosen from their semantic class
([`tools/mvsim_lio/textures.py`](tools/mvsim_lio/textures.py); shared tiles in
`worlds/textures/`, written by `tools/make_textures.py`, and a ground texture
`terrain.png` per terrain world), with normal maps for the relief (joints,
cracks, seams, raised fixtures, stones). Blocks of those classes are textured
too (facades with roofs, tunnel walls, slabs with a ceiling below, curbs;
no normal maps, which MVSim blocks do not have), which needs an MVSim with
MRPT/mvsim#202; other blocks (furniture, vehicles, vegetation...) keep plain
colors. Textures only affect rendering: the LiDAR and IMU data are the same with and
without them.

Each world also sets its lighting for cameras: the sun direction (30 to 50
deg high: visible shadows) and the ambient light. Indoor spaces (office,
warehouse, apartment building, stairwell, parking garage, tunnel,
greenhouse) have ceiling lamps, some with glowing panels on the ceiling.
MVSim renders each view with the sun and the 7 lamps closest to its camera,
so the layouts keep lamps from switching on and off in view (see
[AGENTS.md](AGENTS.md); `tools/light_flicker.py` measures it). Round blocks
are drawn with enough sides to stay within 2 mm (cylinders) or 4 mm (spheres)
of the exact shapes that the LiDAR sees. None of this changes the LiDAR and
IMU data.

<!-- BEGIN gallery -->
### apartment_building

<img src="worlds/apartment_building/screenshot.png" width="49%"> <img src="worlds/apartment_building/trajectories.png" width="40%">

### campus

<img src="worlds/campus/screenshot.png" width="49%"> <img src="worlds/campus/trajectories.png" width="40%">

### forest

<img src="worlds/forest/screenshot.png" width="49%"> <img src="worlds/forest/trajectories.png" width="40%">

### greenhouse

<img src="worlds/greenhouse/screenshot.png" width="49%"> <img src="worlds/greenhouse/trajectories.png" width="40%">

### office

<img src="worlds/office/screenshot.png" width="49%"> <img src="worlds/office/trajectories.png" width="40%">

### open_field

<img src="worlds/open_field/screenshot.png" width="49%"> <img src="worlds/open_field/trajectories.png" width="40%">

### orchard

<img src="worlds/orchard/screenshot.png" width="49%"> <img src="worlds/orchard/trajectories.png" width="40%">

### parking_garage

<img src="worlds/parking_garage/screenshot.png" width="49%"> <img src="worlds/parking_garage/trajectories.png" width="40%">

### parking_lot

<img src="worlds/parking_lot/screenshot.png" width="49%"> <img src="worlds/parking_lot/trajectories.png" width="40%">

### rough_terrain

<img src="worlds/rough_terrain/screenshot.png" width="49%"> <img src="worlds/rough_terrain/trajectories.png" width="40%">

### stair_course

<img src="worlds/stair_course/screenshot.png" width="49%"> <img src="worlds/stair_course/trajectories.png" width="40%">

### stairwell

<img src="worlds/stairwell/screenshot.png" width="49%"> <img src="worlds/stairwell/trajectories.png" width="40%">

### tunnel

<img src="worlds/tunnel/screenshot.png" width="49%"> <img src="worlds/tunnel/trajectories.png" width="40%">

### urban_street

<img src="worlds/urban_street/screenshot.png" width="49%"> <img src="worlds/urban_street/trajectories.png" width="40%">

### warehouse

<img src="worlds/warehouse/screenshot.png" width="49%"> <img src="worlds/warehouse/trajectories.png" width="40%">
<!-- END gallery -->

## Sequences

Every trajectory starts and ends with 3 s at rest (for IMU initialization).
"Carrier" is the platform the motion emulates (see below).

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

Total: 30 trajectories, 148 minutes, per sensor variant.
<!-- END sequences -->

## Sensors and variants

Each trajectory is rendered with these ten variants (files are named
`<rig>-<noise>-<shutter>`):

| variant | LiDAR | LiDAR noise | IMU noise | shutter |
|---|---|---|---|---|
| `os1_32-clean-global` | OS1-32 style | none | none | global |
| `os1_32-clean-rolling` | OS1-32 style | none | none | rolling |
| `os1_32-noisy-global` | OS1-32 style | 2 cm | MEMS (below) | global |
| `os1_32-noisy-rolling` | OS1-32 style | 2 cm | MEMS (below) | rolling |
| `os1_32-real-global` | OS1-32 style | realistic error model (below) | MEMS (below) | global |
| `os1_32-real-rolling` | OS1-32 style | realistic error model (below) | MEMS (below) | rolling |
| `vlp16-noisy-rolling` | VLP-16 style | 2 cm | MEMS (below) | rolling |
| `os1_64-noisy-rolling` | OS1-64 style | 2 cm | MEMS (below) | rolling |
| `os1_64-real-rolling` | OS1-64 style | realistic error model (below) | MEMS (below) | rolling |
| `os1_32_cam-real-rolling` | OS1-32 style, plus [cameras and GNSS](#cameras-and-gnss) | realistic error model (below) | MEMS (below) | rolling |

The `real` variants are the closest to a real sensor and the intended
default for benchmarking; the others isolate one factor at a time. The
noise seed depends only on the sequence, so the variants of a sequence are
paired (e.g. `-global` and `-rolling` share their error parameters).
The `os1_64` variants differ from their `os1_32` counterparts only in the
ring count (same FOV, columns and range, and the same error model
parameters), to compare LiDAR densities.

Rigs (`rigs/*.rig.xml`, sensor parameters pinned in the files). The first three,
and `os1_32_cam` (`os1_32` plus [cameras and GNSS](#cameras-and-gnss)), are rendered in
the published data; the others are defined for
`tools/generate.py` and used by derived works, but not rendered here:

| rig | rings | vertical FOV | columns | rate | range | LiDAR height on `base_link` |
|---|---|---|---|---|---|---|
| `os1_32` | 32, uniform | 45 deg (+-22.5) | 1024 | 10 Hz | 0.5 to 60 m | 0.75 m |
| `vlp16` | 16, uniform | 30 deg (+-15) | 1808 | 10 Hz | 0.4 to 100 m | 0.75 m |
| `os1_64` | 64, uniform | 45 deg (+-22.5) | 1024 | 10 Hz | 0.5 to 60 m | 0.75 m |
| `os1_16` | 16, uniform | 33.2 deg | 1024 | 10 Hz | 0.5 to 120 m | 0.75 m |
| `os1_64_car` | 64, uniform | 42.4 deg | 1024 | 10 Hz | 0.5 to 120 m | 1.80 m |
| `os0_128` | 128, uniform | 90 deg | 1024 | 10 Hz | 0.3 to 50 m | 0.75 m |
| `hdl64` | 64 | -24.8 to +2.0 deg | 2048 | 10 Hz | 0.9 to 120 m | 1.73 m |
| `xt32` | 32 | -16 to +15 deg | 2000 | 10 Hz | 0.5 to 120 m | 0.75 m |
| `qt64` | 64 | 104.2 deg | 600 | 10 Hz | 0.1 to 60 m | 0.75 m |

- **Range noise**: Gaussian, 0.02 m std in the `noisy` variants, none in the
  `clean` ones.
- **Realistic error model** (`real` variants, applied by `mvsim-dataset-gen`
  per ray; error model v2, see below for the first release's): (1) a beam of
  finite divergence, whose footprint seven sub-rays sample (its axis and six
  rays on the cone of half the divergence, weighted as a Gaussian beam). Their
  hits on one surface, or on surfaces closer than the echo separation along
  the beam, form an echo at their power-weighted mean range (power
  `cos(incidence) / r^2`); the strongest echo is the return, reported along
  the axis. At a depth edge, two surfaces within the separation give a mixed
  return between both, which persists while the geometry does. (2) Gaussian
  range noise with std `sqrt(s0^2 + (k r)^2)`, growing with the range `r`;
  (3) a uniform term over the echo's range spread (the footprint on an
  oblique surface, or the depth of an object narrower than the beam), up to
  its value at 80 deg of incidence and at most 0.15 m; (4) a detection range
  `R`: a return needs `cos(incidence) / r^2 >= 1 / R^2`, so that weak returns
  at long range and grazing incidence are lost; (5) per-ring calibration
  errors drawn once per sequence: elevation and azimuth offsets (the ray
  samples the scene along the perturbed direction, but the point is reported
  along the nominal one) and a range bias. The parameters are drawn uniformly
  per sequence and rig from these ranges (`REAL_ERROR_RANGES` in
  `tools/generate.py`), which bracket two real Ouster sensors (a parked
  OS0-32, and the OS1-64 of the Newer College dataset against its TLS map),
  and stored next to each rawlog as `<variant>.errors.json`:

  | parameter | range |
  |---|---|
  | range noise std, constant `s0` | 0.005 to 0.02 m |
  | range noise std, per meter `k` | 5e-4 to 1.5e-3 |
  | full beam divergence | 0.1 to 0.3 deg |
  | echo separation | 1.5 to 3 m |
  | detection range at normal incidence | 110 to 250 m |
  | per-ring elevation offset std | 0 to 0.04 deg |
  | per-ring azimuth offset std | 0 to 0.04 deg |
  | per-ring range bias std | 0 to 0.01 m |

  The first release used another model for the `real`
  variants: no return beyond a maximum incidence angle (78 to 88 deg), the
  footprint spread `r * divergence * tan(incidence)` on every surface, and
  mixed returns drawn at random (probability 0.1 to 0.5) between neighbor
  rays. Against real sensors, its cutoff removed ground returns that they
  keep, and its footprint term was too strong on thin, distant objects.

- **Global shutter**: the whole sweep is cast from the pose at the sweep start;
  every point has `t = 0`.
- **Rolling shutter** (realistic spinning LiDAR): column `c` fires at
  `t = c * 0.1 / columns` s after the sweep start, from the pose at that
  instant. Points are given in the LiDAR frame *at their own firing time*
  (motion-skewed, as real drivers output them); the per-point `t` field lets a
  consumer de-skew them. Column 0 points backwards (azimuth -180 deg, -X) and
  the azimuth grows counter-clockwise (towards +Y).
- **IMU** (`imu1`): 200 Hz, angular velocity and specific force (proper
  acceleration, +9.81 m/s^2 on +Z at rest) in the IMU frame, from finite
  differences of a C2 spline of the trajectory. No orientation output. Noise in
  the noisy variants (per sample at 200 Hz, and bias random walk; biases start
  at zero):

  | | white noise (per sample) | density | bias random walk |
  |---|---|---|---|
  | gyroscope | 3.7e-3 rad/s | 2.6e-4 rad/s/sqrt(Hz) | 2.0e-5 rad/s/sqrt(s) |
  | accelerometer | 3.2e-2 m/s^2 | 2.3e-3 m/s^2/sqrt(Hz) | 1.0e-3 m/s^2/sqrt(s) |

- **Wheel odometry** (`odom`): planar odometry at 10 Hz derived from the
  ground truth (1% relative noise in the noisy variants). It is written for
  every carrier, including the handheld, legged and dog ones, where it is not
  physically meaningful: do not use it for those sequences. It is the
  horizontal projection of the path, so on slopes and stairs it also disagrees
  with any body-frame motion estimate. Both MOLA state estimators (the simple
  one that `mola-lo-cli-rawlog` uses by default, and the smoother) fuse every
  odometry label by default: set `do_process_odometry_labels_re: "^$"` in
  their YAML for these carriers, and whenever a LiDAR-only or LiDAR-inertial
  method is evaluated.
- **Intensity**: not generated (MVSim has no material model).

### Cameras and GNSS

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
- **Renderer**: every image was rendered on an NVIDIA GPU (`<variant>.renderer.txt`; before
  release `v3.2`, three sequences came from Mesa's software OpenGL).

### Frames and extrinsics

All rotations between sensor frames are identity.

| frame | position in `base_link` |
|---|---|
| `lidar1` | (0, 0, 0.75) m |
| `imu1` | (0.05, -0.03, 0.45) m |

The ground truth is the pose of `base_link`, whose height above the ground
depends on the carrier platform the trajectory emulates:

| carrier | `base_link` above ground | LiDAR above ground | motion |
|---|---|---|---|
| `car` | 1.15 m | 1.90 m | up to 15 m/s, lateral acceleration <= 2.5 m/s^2, body tilted by the terrain under a 2.7 x 1.6 m wheelbase |
| `ugv` | 0.00 m | 0.75 m | up to 3 m/s, in-place turns and spins, tilted by the terrain under a 0.8 x 0.6 m footprint |
| `legged` | 0.35 m | 1.10 m | up to 1.8 m/s, gait bobbing (1.2 cm) and sway (1 deg), pitched along stairs |
| `handheld` | 0.75 m | 1.50 m | up to 1.8 m/s, gait bobbing (2.5 cm) and sway (1.5 deg), slow look-around yaw |
| `dog` | 0.00 m | 0.75 m | quadruped robot: up to 1.5 m/s (body center; the ground-level `base_link` sways slightly faster) on the flat and 0.3 to 0.6 m/s on stairs; 2 Hz trot with a 0.8 cm body bounce at 4 Hz, roll (2 deg), pitch (1.5 deg) and yaw (1 deg) oscillations; on stairs an extra bounce (1.5 cm) and pitch (2 deg) per tread, and the body pitched at 85% of the stair slope; gait rotations pivot about the body center, 0.45 m above `base_link` |

Stair types: straight flights (`stair_course`), a spiral stair
(`stair_course`), U-shaped stairs with a well (`stairwell`) and dog-leg stairs
with a central wall (`apartment_building`). Steps are boxes; the spiral's
treads are rectangular boxes around a central column.

### Conventions

- World frame: Z up, gravity 9.81 m/s^2 along -Z. Units: meters, seconds,
  radians.
- Timestamps: seconds, starting at `t = 100 s` for every sequence (never 0,
  which some tools read as "unset"). LiDAR observations are stamped at the
  sweep start; per-point `t` is relative to that stamp.
- TUM files: `timestamp x y z qx qy qz qw` (the pose of the frame in the
  world).
- Trajectories are defined in `worlds/<world>/trajectories/<traj>.tum` (20 Hz
  knots, 50 Hz for the `dog` sequences so that the gait survives the spline;
  `base_link`); the generator interpolates them with a C2 spline
  (`tools/mvsim_lio/densify.py`).

### Semantic labels

Every primitive of the worlds has a semantic class, and every discrete object
(a car, a tree with its trunk and foliage, a desk...) an instance id
(`tools/mvsim_lio/labels.py`; the world builder's `semantic()` and
`instance()` contexts). Rendered with `tools/generate.py --labels` (MVSim with
MRPT/mvsim#182), each point gets two `uint16` fields: `label`, the class of
the surface its ray hit, and `instance` (0 for extended surfaces such as
roads, terrain, floors and walls). Mixed returns, a range between two
surfaces (in the `real` variants, an echo that joins hits on different
surfaces), are labeled `outlier`. Labels never change the points: a labeled
render is identical to the unlabeled one with the same MVSim build.
All variants carry the labels.
Outdoor classes reuse the SemanticKITTI raw label ids; indoor ones start at
100.

| id | class |
|---|---|
| 0 | unlabeled |
| 1 | outlier |
| 10 | car |
| 20 | other-vehicle |
| 40 | road |
| 44 | parking |
| 48 | sidewalk |
| 49 | other-ground |
| 50 | building |
| 51 | fence |
| 52 | other-structure |
| 70 | vegetation |
| 71 | trunk |
| 72 | terrain |
| 80 | pole |
| 81 | traffic-sign |
| 99 | other-object |
| 100 | floor |
| 101 | ceiling |
| 102 | wall |
| 103 | column |
| 104 | stairs |
| 105 | table |
| 106 | chair |
| 107 | shelf |
| 108 | other-furniture |
| 109 | goods |

## Files

Per sequence, under `<world>/<trajectory>/`:

| file | contents |
|---|---|
| `<variant>.rawlog` | MRPT rawlog (gzip): `CObservationPointCloud` (`lidar1`, a `CGenericPointsMap` with fields `x y z t ring label instance`; `sensorPose` = `lidar1` in `base_link`), `CObservationIMU` (`imu1`; `sensorPose` = `imu1` in `base_link`), `CObservationOdometry` (`odom`), in time order |
| `<variant>.gt.tum` | `base_link` ground truth at the sweep start times (10 Hz) |
| `<variant>.lidar1.gt.tum` | `lidar1` ground truth at the sweep start times |
| `<variant>.gen.log` | generator command line and log |
| `<variant>.errors.json` | `real` variants only: the drawn parameters of the realistic LiDAR error model |
| `gt_200hz.tum` | `base_link` ground truth at 200 Hz (same for every variant) |
| `<variant>_Images.tar` | `os1_32_cam-real-rolling` only: the camera images (8-bit gray PNG), one uncompressed tar per sequence. Extract it next to the rawlog (`tar -xf`): the rawlog refers to `<variant>_Images/<camera>_<index>.png` |
| `<variant>.gt.yaml` | `os1_32_cam-real-rolling` only: every sensor's pose in `base_link`, camera intrinsics and distortion, rates and noise parameters, and the georeference |
| `<variant>.camchain.yaml`, `<variant>.imu0.yaml` | `os1_32_cam-real-rolling` only: Kalibr calibration of `cam0` to `cam2` (intrinsics, distortion, `T_cam_imu` to `imu1`) and of the IMU (noise densities), as `rawlog-to-euroc` writes them |
| `<variant>.<receiver>.gnss.txt` | `os1_32_cam-real-rolling` only: GNSS error ground truth per epoch: visible sky fraction, quality in effect or outage, and the ENU error added to the fix (total, correlated part, event offset) |
| `<variant>.imu1.bias.txt` | `os1_32_cam-real-rolling` only: IMU bias ground truth (gyroscope and accelerometer) at every sample |
| `<variant>.renderer.txt` | `os1_32_cam-real-rolling` only: the OpenGL renderer of its images |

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

Reference maps: `tools/map_export` builds the exact point-cloud map of what
the sensor saw (a `clean` variant placed with `gt_200hz.tum`), or the map
implied by an estimated trajectory, for map-quality metrics (see its
[README](tools/map_export/README.md)).

Note that some odometry systems stamp a scan at its mid-sweep time (MOLA does
for rolling-shutter data, +0.05 s): compare against the ground truth at the
estimate's own timestamps (e.g. interpolating `gt_200hz.tum`), not by
nearest-stamp association with the 10 Hz files.

### Plain-text copy

Every rawlog also exists as plain-text tables compressed with xz, under
`text/<world>/<trajectory>/<variant>/`: `lidar.txt.xz` (one point per line,
`t_ns x y z ring label instance`), `sweeps.txt.xz`, `imu.txt.xz`, `odometry.txt.xz`,
`extrinsics.yaml` and copies of the ground truth files. They need neither MRPT nor ROS:
[`tools/mvsim_lio_text.py`](tools/mvsim_lio_text.py) reads them with Python and NumPy only, and
[`hf/text_README.md`](hf/text_README.md) describes the format (`tools/export_text.sh` writes them, with `rawlog-to-text` from `tools/rawlog_tools`). Point coordinates are rounded to 1 mm.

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
rawlog2rosbag -i $S/os1_32-noisy-rolling.rawlog -o office_spins_os1_32-noisy-rolling \
  --gt-tum $S/gt_200hz.tum
```

| topic | type | contents |
|---|---|---|
| `/lidar1/points` | `sensor_msgs/PointCloud2` | one sweep per message (10 Hz), in the `lidar1` frame: `x y z t` (float32), `ring label instance` (uint16). `t` is in seconds from the header stamp, the sweep start |
| `/imu1/imu` | `sensor_msgs/Imu` | 200 Hz angular velocity and specific force, in the `imu1` frame (no orientation) |
| `/odom/odom` | `nav_msgs/Odometry` | wheel odometry, `odom` to `base_link` (10 Hz) |
| `/tf` | `tf2_msgs/TFMessage` | `odom` to `base_link`, from the wheel odometry |
| `/tf_static` | `tf2_msgs/TFMessage` | `base_link` to `lidar1` and `imu1` (see [Frames and extrinsics](#frames-and-extrinsics)) |
| `/ground_truth` | `nav_msgs/Odometry` | with `--gt-tum`: `base_link` in the `map` frame |

- Stamps start at 100 s (see [Conventions](#conventions)): play the bag with
  `ros2 bag play --clock` and run the nodes with `use_sim_time:=true`.
- To leave the wheel odometry and its `/tf` out of the bag (e.g. for a LiDAR-inertial method
  that publishes `odom` itself), pass `-c no_odom.yaml` with:
  ```yaml
  sensors:
    odom:
      skip: true
  ```
- Size and speed, for `office/spins` (a 520 MiB rawlog, 159 s): 30 s and 818 MiB
  with the default MCAP `zstd_fast` preset; `--storage-preset zstd_small` writes
  518 MiB but takes 13 min; `--storage-id sqlite3` 1.1 GiB.
- Add `--no-latched-qos` for bags to be read by ROS 2 Humble.

## How to regenerate

Requirements: Python 3 with numpy, scipy, matplotlib and Pillow, and a build
of MVSim's `develop` branch that
includes MRPT/mvsim #168, #170 and #171 (see [AGENTS.md](AGENTS.md)): exact
IMU timestamps (without them the simulated accelerometer is wrong by several
m/s^2), IMU kinematics at the IMU mounting pose (lever arm), and a heightfield
speed-up (without it terrain worlds render about 100x slower).
`tools/check_imu.py <world> <traj>` checks the IMU of a generated clean
sequence against the trajectory.

```bash
# MVSim built with colcon, e.g. in ~/ros2_ws: colcon build --packages-select mvsim
export MVSIM_LIO_MVSIM_INSTALL=/path/to/mvsim/install   # if not in ~/ros2_ws/install
source tools/env.sh
tools/make_textures.py             # worlds/textures/*.png, normal maps (committed; only to change them)
tools/build_worlds.py              # worlds/*/world.xml, terrain*.png, trajectories, plots
tools/generate.py --jobs 5 --cores-per-job 8   # all sequences and the nine variants
tools/screenshot.py                # worlds/*/screenshot*.png
tools/make_banner.py --maps <dir> --images <data>  # docs/banner.{gif,mp4} (maps from tools/map_export)
tools/validate_mola.py --variant os1_32-noisy-rolling   # optional sanity check
tools/make_docs.py --manifest      # README tables, MANIFEST.tsv, SHA256SUMS
```

`tools/generate.py --worlds forest --trajs trail_loop --variants os1_32-noisy-rolling`
renders a single sequence. Outputs are byte-for-byte reproducible with the same
MVSim build.

### Data provenance

The `real` variants (`os1_32-real-*`, `os1_64-real-rolling`) are the error
model v2 renders of 2026-11-21: MVSim `develop` at 8a45b9e1 (the merge of
MRPT/mvsim#185, beam model and detection range; rendered from its head
513fbd7f, the same tree), with the v2 parameter ranges (release `v2.0`; `v2.1` added the plain-text
copy, same rawlogs). Every other
published file comes from one MVSim build: 2.1.0 (`develop` at 1ffefda4)
plus MRPT/mvsim#182 (point labels) and #183 (IMU sensor pose).
`tools/generate.py` with that build reproduces them byte for byte, and so
does `develop` at 8a45b9e1. The camera variant `os1_32_cam-real-rolling` (release `v3.0`) was rendered on
2026-11-30 and 2026-12-01 with MVSim `develop` at 570499d9 (gray cameras, MRPT/mvsim#203) and MRPT
`develop` at 38757787, from the worlds and rig of this repository at 15c2ceb; its LiDAR, IMU and
odometry data equal those of `os1_32-real-rolling`, byte for byte. 17 sequences, whose
worlds have large ground planes, were rendered again with MVSim at e90f4e82 (ground planes drawn
as a grid of small cells, MRPT/mvsim#204): with Mesa's software renderer, those planes cast false
shadows on themselves. 7 sequences rendered on a second machine had densified
trajectories that differed from the reference ones in the last printed digit of a few poses
(1e-12); their LiDAR, IMU and odometry observations were then copied from `os1_32-real-rolling`
with `replace-streams` (`tools/rawlog_tools`), and their camera and GNSS data are as rendered.
The GNSS of the two `greenhouse` sequences was generated again with MVSim at b57c5d39, whose
sky visibility model lets part of the signal through covers (MRPT/mvsim#205): the plastic film of
the greenhouse passes 70% of it, where the first render had treated it as opaque (an outage at
every epoch). It was spliced into those rawlogs with `splice-streams` (`tools/rawlog_tools`), from a
run with the same sensors (tiny images, few LiDAR rays); every other observation is as rendered.
Release `v3.1` (2026-12-02) replaces the camera images of the five `apartment_building` and
`stairwell` sequences. MVSim's renderer took the heights of doors and windows as absolute, so the
walls of the upper floors showed neither to the cameras, and the robot went through closed walls
where its LiDAR saw the doorway. They were rendered again with MVSim `develop` at bd239eb8 (the merge
of MRPT/mvsim#206), which draws openings at their heights above the wall base, as the ray tracer
always did; their LiDAR, IMU, odometry and GNSS data are unchanged.
Release `v3.2` (2026-12-04) replaces the stereo images (`cam0`, `cam1`) of all 30 sequences. The
renderer applied the lens distortion with an inverse that stopped after five iterations, so the
images were up to 0.28 px off the released camera model at the image periphery. They were rendered
again with MVSim `develop` at 26ad7c74 and MRPT at 38757787 plus MRPT/mrpt#1533 (the inverse
iterated to convergence), on an NVIDIA GPU, with the release's seeds and parameters; the ground
truth and image names were checked equal to the release. The three sequences whose v3.1 images
came from Mesa's software renderer (`office/spins`, `rough_terrain/traverse_fast`,
`stair_course/dog_course`) got all three cameras rendered again, so every image now comes from the
same renderer. Every other file is unchanged. Only the latest release is hosted on the Hub.

How the files got there:

- The 2026-11-04 release (the first 13 worlds) was rendered with a local
  build of the three fixes before their upstream review. The robot dog
  sequences (`apartment_building/*`, `stair_course/*`, `stairwell/dog_floors`)
  were rendered on 2026-11-06 with upstream `develop` at 7b203a52, which
  merged those fixes, and `stairwell/handheld_stairs` and
  `stairwell/legged_floors` were rendered again with it.
- The `os1_32-real-*` variants were rendered on 2026-11-11 (`develop` at
  5c7e3a86, which added the realistic error model), and the `os1_64-*`
  variants on 2026-11-12 with the current build.
- All other files were then rendered again with the current build, to add
  the labels. Each `os1_32-real-*` file was replaced only if its points and
  ground truth were identical to the released file (all 60 were).
  `os1_32-clean-rolling` (2026-11-13), `os1_32-clean-global`,
  `os1_32-noisy-*` and `vlp16-noisy-rolling` (2026-11-15) were replaced in
  full: the files from 7b203a52 came out identical, and those of the
  2026-11-04 release differ as described next.

The review of the timestamp fix made the trajectory interpolation use times
relative to the first knot. Renders with upstream MVSim therefore differ from
the 2026-11-04 files at the float-rounding level: in the LiDAR points, and in
a few ground-truth lines in the last printed digit (1e-6) of a quaternion
component. Through rays that graze an edge, that can move a single point by
up to the range jump, and change the point count of a few sweeps. In the
noisy variants, a changed point count shifts the random draws that follow, so
most points of the `os1_32-noisy-rolling` and `vlp16-noisy-rolling` files
(and of `campus/ring_drive/os1_32-noisy-global`) got new noise values from the
same distributions.

Until MRPT/mvsim#183, the generator left the `sensorPose` of the IMU
observations at the identity (the samples were already simulated at the
mounting pose). The 2026-11-12 in-place fix of the `os1_32-*` and `vlp16-*`
files ([`tools/rawlog_tools`](tools/rawlog_tools/README.md)) is superseded by
the renders above.


<!-- BEGIN gentime -->
Generation speed (simulated seconds per wall-clock second; cores per job in each column, Xeon E5-2696 v4 at 2.2 GHz, on a shared machine), per world and variant:

| world | os1_32-clean-global (8 cores) | os1_32-clean-rolling (4 cores) | os1_32-noisy-global (8 cores) | os1_32-noisy-rolling (8 cores) | os1_32-real-global (8 cores) | os1_32-real-rolling (8 cores) | vlp16-noisy-rolling (8 cores) |
|---|---|---|---|---|---|---|---|
| apartment_building | 2.1x | 2.1x | 2.3x | 2.2x | 0.9x | 1.0x | 2.2x |
| campus | 3.7x | 3.4x | 3.4x | 3.5x | 2.7x | 1.9x | 3.4x |
| forest | 2.3x | 2.2x | 2.4x | 2.3x | 1.3x | 1.2x | 2.3x |
| greenhouse | 2.0x | 1.9x | 1.8x | 1.8x | 0.9x | 0.8x | 2.1x |
| office | 2.8x | 2.7x | 2.5x | 2.4x | 1.3x | 1.3x | 2.7x |
| open_field | 5.4x | 4.0x | 5.3x | 4.7x | 4.3x | 4.4x | 4.6x |
| orchard | 2.5x | 2.5x | 2.9x | 2.4x | 2.0x | 2.0x | 2.5x |
| parking_garage | 2.9x | 2.2x | 2.5x | 2.3x | 1.3x | 1.3x | 2.6x |
| parking_lot | 4.8x | 4.6x | 3.6x | 3.7x | 2.6x | 2.6x | 3.6x |
| rough_terrain | 4.4x | 3.5x | 3.6x | 3.8x | 3.3x | 2.9x | 4.0x |
| stair_course | 2.8x | 2.3x | 2.2x | 2.0x | 1.0x | 1.3x | 2.8x |
| stairwell | 2.4x | 2.1x | 2.3x | 2.2x | 1.0x | 1.0x | 2.5x |
| tunnel | 4.0x | 3.5x | 2.4x | 2.4x | 1.2x | 1.5x | 3.0x |
| urban_street | 3.1x | 2.6x | 2.2x | 2.2x | 1.3x | 1.1x | 2.5x |
| warehouse | 1.9x | 1.4x | 1.7x | 1.6x | 0.5x | 0.5x | 1.9x |
<!-- END gentime -->

## Validation with MOLA LiDAR odometry

As a sanity check of data, timestamps, extrinsics and ground truth, every sequence was run through MOLA LiDAR odometry
(`mola-lo-cli-rawlog`, default `lidar3d-default` pipeline, no loop closure).
Its default state estimator also fuses the `odom` stream, so these are not
LiDAR-only results; the stream matters mostly where the scans do not
constrain the motion along the path (tunnels). Metrics are for the translation of `base_link`, with the ground truth
interpolated at the estimate timestamps: APE RMSE after SE(3) alignment, and
end-point drift (aligning only the first pose) as a percentage of the
distance traveled.

<!-- BEGIN validation -->
| sequence | os1_32-clean-global: APE SE(3) / drift | os1_32-noisy-rolling: APE SE(3) / drift |
|---|---|---|
| `apartment_building/dog_floors` | 0.11 m / 0.00 % | 0.14 m / 0.00 % |
| `apartment_building/dog_stairs` | 0.11 m / 0.00 % | 0.13 m / 0.00 % |
| `campus/long_tour` | 10.97 m / 1.66 % | 9.77 m / 1.72 % |
| `campus/ring_drive` | 22.91 m / 2.65 % | 38.73 m / 3.68 % |
| `forest/crossing` | 0.01 m / 0.44 % | 0.01 m / 0.41 % |
| `forest/trail_loop` | 0.24 m / 0.13 % | 3.63 m / 3.89 % |
| `greenhouse/aisles` | 0.00 m / 0.00 % | 0.02 m / 0.00 % |
| `greenhouse/walk` | 0.00 m / 0.00 % | 0.06 m / 0.00 % |
| `office/spins` | 0.05 m / 0.00 % | 0.11 m / 0.00 % |
| `office/walk` | 0.06 m / 0.00 % | 0.09 m / 0.00 % |
| `open_field/lap` | 13.79 m / 10.62 % | 14.21 m / 9.10 % |
| `open_field/zigzag` | 9.58 m / 4.07 % | 15.20 m / 6.69 % |
| `orchard/headland` | 0.31 m / 0.31 % | 0.75 m / 0.83 % |
| `orchard/rows` | 0.01 m / 0.02 % | 0.03 m / 0.07 % |
| `parking_garage/up_down` | 0.12 m / 0.00 % | 0.12 m / 0.01 % |
| `parking_garage/walk_down` | 0.13 m / 0.10 % | 0.23 m / 0.13 % |
| `parking_lot/search` | 0.01 m / 0.00 % | 0.14 m / 0.04 % |
| `parking_lot/ugv_loop` | 0.01 m / 0.00 % | 0.07 m / 0.05 % |
| `rough_terrain/hill_loop` | 1.21 m / 0.19 % | 1.65 m / 0.32 % |
| `rough_terrain/traverse_fast` | 0.14 m / 0.13 % | 0.22 m / 0.80 % |
| `stair_course/dog_course` | 0.04 m / 0.00 % | 0.07 m / 0.01 % |
| `stairwell/dog_floors` | 0.14 m / 0.00 % | 0.16 m / 0.01 % |
| `stairwell/handheld_stairs` | 0.01 m / 0.00 % | 0.06 m / 0.01 % |
| `stairwell/legged_floors` | 0.13 m / 0.00 % | 0.13 m / 0.00 % |
| `tunnel/car_through` | 1.27 m / 0.03 % | 2.80 m / 0.29 % |
| `tunnel/ugv_inspection` | 8.83 m / 4.23 % | 11.98 m / 5.33 % |
| `urban_street/car_loops` | 0.02 m / 0.00 % | 1.16 m / 0.11 % |
| `urban_street/pedestrian` | 0.01 m / 0.00 % | 1.77 m / 1.18 % |
| `warehouse/aisles` | 0.00 m / 0.00 % | 0.01 m / 0.01 % |
| `warehouse/walk` | 0.01 m / 0.01 % | 0.12 m / 0.18 % |
<!-- END validation -->

Reading the table:

- With clean, global-shutter data, the structured worlds come out at the
  millimeter to centimeter level (e.g. `greenhouse/aisles` 1 mm,
  `warehouse/aisles` 2 mm, `urban_street/car_loops` 2 cm over 2.9 km). This
  confirms that the data, timestamps, extrinsics and ground truth agree.
- The sequences where the odometry fails also fail with clean data, so they
  fail because of the scene, not because of errors in the data:
  `open_field` (ground-dominated scans with few objects in range: the
  translation is underestimated from the first meters), `tunnel/ugv_inspection`
  (motion along the tunnel axis is unconstrained), and `campus` (the open lawn
  of the sports field, and the 400 m east-west straights of the ring road
  with only thin lamp posts and trees in range).
- `forest/trail_loop` drifts with the noisy sensor (3.9%) but not with the
  clean one (0.13%): range noise on porous canopies, combined with the legged
  gait.
- The greenhouse and orchard rows, although repetitive, turned out easy for
  this scan-to-map odometry.
- The robot dog sequences (stairs of all four types, bare apartment rooms)
  stay at 4 to 16 cm APE and below 0.02% drift, also with noise: trot and
  stair motion do not break this odometry, which de-skews with a
  constant-velocity model. Their IMU carries the gait (about 2.6 m/s^2 std
  vertically on flat ground), which is what LiDAR-inertial methods have to
  cope with.

### Difficulty classes

Each sequence is scored by the median, over seven LiDAR and LiDAR-inertial odometry methods with their default settings (MOLA-LO, MOLA-LIO,
KISS-ICP, DLIO, FAST-LIO2, GLIM, EllipseLIO; no loop closure, no wheel odometry), of
the APE as a percentage of the path length on `os1_32-clean-global`, where only the
scene and the motion make a sequence hard (a failed run counts as 10 %). The 30
sequences are split into tertiles. This replaces a first ranking made with the run
above alone.

| class | score | sequences |
|---|---|---|
| easy | 0.0023 to 0.0267 % | `urban_street/pedestrian`, `urban_street/car_loops`, `greenhouse/walk`, `parking_lot/search`, `warehouse/walk`, `greenhouse/aisles`, `orchard/rows`, `warehouse/aisles`, `parking_lot/ugv_loop`, `parking_garage/up_down` |
| moderate | 0.0296 to 0.104 % | `forest/crossing`, `forest/trail_loop`, `office/walk`, `stair_course/dog_course`, `parking_garage/walk_down`, `office/spins`, `stairwell/legged_floors`, `orchard/headland`, `apartment_building/dog_floors`, `stairwell/handheld_stairs` |
| hard | 0.128 to 10 % | `apartment_building/dog_stairs`, `stairwell/dog_floors`, `rough_terrain/hill_loop`, `rough_terrain/traverse_fast`, `campus/long_tour`, `campus/ring_drive`, `open_field/zigzag`, `open_field/lap`, `tunnel/car_through`, `tunnel/ugv_inspection` |

## Evaluation code

[`evaluation/`](evaluation/) holds the runner, the method configurations, the trajectory and map metrics, the tuning grid and the comparison of the LiDAR error model with real sensors used for the paper, and the commits of the method build.

Results for the leaderboards at <https://benchmarks.mrpt.org>: [evaluation/SUBMISSION.md](evaluation/SUBMISSION.md) gives the file format, and `evaluation/make_submission.py` and `evaluation/check_submission.py` pack and check a submission with the server's own checks.

## Dataset manifest

Generated data size per world (all variants). The full list of files with
their sizes and SHA-256 checksums is in [MANIFEST.tsv](MANIFEST.tsv) and
[SHA256SUMS](SHA256SUMS) (`sha256sum -c SHA256SUMS` from the data directory).

<!-- BEGIN manifest -->
| world | rawlogs | files | size |
|---|---|---|---|
| apartment_building | 20 | 126 | 37.9 GB |
| campus | 20 | 126 | 55.4 GB |
| forest | 20 | 126 | 28.1 GB |
| greenhouse | 20 | 126 | 37.2 GB |
| office | 20 | 126 | 22.4 GB |
| open_field | 20 | 126 | 25.6 GB |
| orchard | 20 | 126 | 35.8 GB |
| parking_garage | 20 | 126 | 21.5 GB |
| parking_lot | 20 | 126 | 22.3 GB |
| rough_terrain | 20 | 126 | 22.3 GB |
| stair_course | 10 | 63 | 9.4 GB |
| stairwell | 30 | 189 | 39.6 GB |
| tunnel | 20 | 126 | 24.9 GB |
| urban_street | 20 | 126 | 44.8 GB |
| warehouse | 20 | 126 | 25.0 GB |
| **total** | 300 | 1890 | **452.4 GB** |
<!-- END manifest -->

## Limitations

- Geometry is restricted to what `mvsim-dataset-gen` ray-traces exactly:
  vertical prisms (boxes, walls), cylinders, spheres, wedges (ramps, roofs),
  horizontal planes and heightfields. 3D mesh models (`<visual>` models) are
  not ray-traced, so trees are made of trunks, branches and clusters of small
  spheres, and cars of boxes and wheels.
- No glass: windows and doors are open gaps. No intensity, multi-echo or
  reflections. The beam model, the detection range, mixed returns and
  per-beam calibration errors exist only in the `real` variants, and are
  geometric models (there is no material model: every surface reflects
  alike).
- The scenes are static (no dynamic objects).
- Cameras: fixed exposure (no auto exposure), no lens flare, no rolling shutter, no
  camera-IMU time offset. GNSS errors depend on the visible sky only (no multipath model).
- The IMU has white noise and bias random walk, but no initial bias, scale
  factor or axis misalignment errors. All sensors share one clock (no time
  offsets).

## License

- Code, world files, trajectories and sensor definitions in this repository:
  BSD 3-Clause, see [LICENSE](LICENSE).
- Generated datasets (`.rawlog`, `.gt.tum`): CC BY 4.0, see
  [DATA_LICENSE.md](DATA_LICENSE.md). Commercial use and model training are
  allowed with attribution.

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
