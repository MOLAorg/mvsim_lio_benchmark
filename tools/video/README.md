# Sequence videos

One video per sequence of MVSim-SLAM-Bench (renders with the `os1_32_cam`
rig: LiDAR, IMU, stereo pair, fisheye, two GNSS receivers), for YouTube:
3840x2160, 20 fps (the camera rate, real time), H.264 (libx264, CRF 17,
`-preset slow`, yuv420p BT.709, `+faststart`).

Layout (dark theme):

- Header: dataset, world / trajectory, carrier, sensors, elapsed / total
  time, speed.
- Top: the stereo pair `cam0 | cam1` and the fisheye `cam2`.
- Bottom left, two 3D panels rendered with OpenGL by `bench-video-panels`:
  - LiDAR: the last sweep colored by range (turbo), a recent map (the past
    30 s of sweeps placed with the ground truth, voxel-decimated, gray by
    height), the ground-truth path (past solid, future dashed) and the
    carrier, from a chase camera behind and above it (yaw and position
    smoothed, distance growing with the speed, per carrier).
  - World: the MVSim world as the cameras see it, from an oblique camera that
    follows the carrier, with the path (past bright, future dim), a simple
    model of the carrier (box, or a person for `handheld`) and a top-view
    minimap of the whole path.
  - Indoors, in tunnels and in multi-storey buildings (worlds whose
    screenshots use a cutaway), both panels hide what lies more than 2.5 m
    above the ground under the carrier (roofs, ceilings, upper floors),
    frame by frame.
- Right: the IMU over the last 10 s (gyroscope; accelerometer with z - g),
  and the GNSS receivers over the whole sequence with a time cursor: the
  solution type of each one (RTK fixed, float, single, outage), the reported
  horizontal sigma, sqrt(sigma_e^2 + sigma_n^2), and the actual horizontal
  error (log scale).
- An intro card (world and trajectory description from the world README and
  `stats.json`, carrier, duration, length, max speed, sensors from
  `<variant>.gt.yaml`) and an outro card with links (`LINKS` in
  `make_video.py`: placeholders until the release).

## Build

`bench-video-panels` needs MRPT 3 and the MVSim simulator library (to load
the world XML), e.g. those of `~/mvsim_bench_ws`:

```bash
source ~/mvsim_bench_ws/install/setup.bash   # (server: ~/mvsim_bench_ws/setup.bash)
export CMAKE_PREFIX_PATH=$HOME/mvsim_bench_ws/install/mvsim:$CMAKE_PREFIX_PATH
cmake -S tools/video -B build/video -DCMAKE_BUILD_TYPE=Release && cmake --build build/video
cmake -S tools/rawlog_tools -B build/rawlog_tools -DCMAKE_BUILD_TYPE=Release && \
  cmake --build build/rawlog_tools --target rawlog-to-text
```

`make_video.py` finds both tools in `build/` (or in `PATH`, or with
`--panels-bin` and `--rawlog-to-text`). Python: numpy, Pillow, matplotlib,
PyYAML; and ffmpeg with libx264.

## Usage

```bash
# A 30 s sample, with the cards:
tools/video/make_video.py /data/cameras/tunnel/car_through --out tunnel_car_through.mp4 \
    --t-start 0 --t-end 30 --stills 5 20
# The whole sequence:
tools/video/make_video.py /data/cameras/tunnel/car_through --out tunnel_car_through.mp4
```

The sequence directory is `<world>/<traj>` (names taken from the path, or
`--world`, `--traj`) with the files of the `os1_32_cam-real-rolling`
variant (`--variant`): the rawlog, `.gt.tum` (and `gt_200hz.tum`),
`.gt.yaml`, the GNSS epochs files `.gnss_rtk.gnss.txt` and
`.gnss_spp.gnss.txt`, and the images in `<variant>_Images/` or
`<variant>_Images.tar` (read in place). The IMU and GNSS tables come from
`rawlog-to-text --no-points`, run into the work directory (`--work`, default
`<out>_work/`; small files) unless `--txt` points to an existing export.

Options: `--t-start/--t-end` (seconds from the start of the sequence),
`--scale 1` for a 1080p preview, `--intro/--outro` card durations (0: none),
`--crf`, `--preset`, `--stills T ...` (also save those frames as PNG),
`--cut-above` (cutaway height, default by world), `--world-every N` (render
the world panel every N frames, for heavy worlds), `--no-world-shadows`,
`--gl-threads N` (Mesa llvmpipe threads).

OpenGL is off-screen (EGL): a GPU if there is one, else Mesa llvmpipe (set
`LP_NUM_THREADS`, or `--gl-threads`). On a shared machine, limit the job,
e.g. `systemd-run --user --scope -p CPUQuota=400% -p MemoryMax=8G nice -n 19
tools/video/make_video.py ...`.

`bench-video-panels` can also be run alone (`--out DIR` writes PNG files;
run it without arguments for its options).

## Speed

Per 4K frame, tunnel / car_through on the server (Xeon E5-2696 v4, busy, no
GPU: Mesa llvmpipe), CPU time:

| part | CPU time per frame |
|---|---|
| composition (Python, one core) | 0.14 s |
| LiDAR panel (llvmpipe) | about 0.1 s |
| world panel (llvmpipe) | about 1.1 s (0.58 s with 2 threads) |
| x264, CRF 17, `slow` (`medium`) | 2.2 s (1.4 s, same size) |

End to end, 1.2 frames/s within a 4-core quota (about 3.4 CPU-s per frame):
a 150 s sequence (3000 frames) takes about 40 min. The world panel depends
on the world (lights, shadows, triangles); `--world-every 2` halves it and
`--preset medium` saves a third of the encoder time.

## YouTube titles, descriptions and links

`youtube_meta.py <camera variant root>` writes `videos.json`: per sequence, the
video file name, a YouTube title and description (world, trajectory, carrier,
GNSS availability, sensors, links). After uploading, fill in each `url` (and
`playlist`): `tools/make_docs.py` then adds a video column to the sequence
tables of `README.md`, `hf/README.md` and the world READMEs. Rerunning
`youtube_meta.py` keeps the URLs. Upload the videos as unlisted, not private:
private videos only play for invited accounts.
