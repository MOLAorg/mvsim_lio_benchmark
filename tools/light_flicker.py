#!/usr/bin/env python3
"""Measures the flicker of a world's lamps in camera images: MVSim renders
each view with the sun and only the 7 point/spot lights closest to the
camera (distance minus range), so lamps switch on and off as it moves.

Renders a stretch of a trajectory with mvsim-dataset-gen and a temporary rig
with one pinhole camera (752 x 480, 20 Hz, 0.6 m above base_link), with all
the lamps, as a dataset gets it. Then, for every frame where the set of lamps
in use changes, renders the same pose again with the previous frame's set
(at most 7 lamps, so all on): their difference is the brightness jump that
the switch causes, with no motion in it. Also reports the light missing from
the lamps that are off: the sum of renders of groups of 7 lamps (lamps add
up linearly before the sRGB encoding) minus the extra copies of the
lamp-free render is the image with every lamp on. Gray levels (0-255).

Usage: tools/light_flicker.py <world> <traj> [--t0 S] [--duration S] [--out DIR]
       tools/light_flicker.py <world> <traj> --plan
"""
import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tools'))

import build_worlds  # noqa: E402
from build_worlds import load_world_module  # noqa: E402
from mvsim_lio import densify  # noqa: E402
from mvsim_lio.textures import TILE_DIR, Textures  # noqa: E402
from mvsim_lio.world import NORMAL_FILE, TEXTURE_FILE  # noqa: E402

MAX_LAMPS = 7  # lights per view, besides the sun
PATCH = 16
GEN = os.environ.get('MVSIM_LIO_DATASET_GEN', 'mvsim-dataset-gen')

# Camera on base_link: 0.1 m ahead and 0.6 m above, looking forward.
RIG = '''<vehicle:class name="lio_rig">
  <dynamics class="differential">
    <l_wheel pos="0.0 0.3" mass="4.0" width="0.10" diameter="0.30" />
    <r_wheel pos="0.0 -0.3" mass="4.0" width="0.10" diameter="0.30" />
    <chassis mass="15.0" zmin="0.05" zmax="0.30"> </chassis>
    <controller class="twist_ideal"> </controller>
  </dynamics>
</vehicle:class>
<vehicle name="r1" class="lio_rig">
  <init_pose>0 0 0</init_pose>
  <sensor class="camera" name="cam0">
    <pose_3d>0.1 0 0.6 -90 0 -90</pose_3d>
    <sensor_period>0.05</sensor_period>
    <ncols>752</ncols> <nrows>480</nrows> <cx>375.5</cx> <cy>239.5</cy>
    <fx>400</fx> <fy>400</fy> <clip_min>0.05</clip_min> <clip_max>1000</clip_max>
  </sensor>
  <!-- The generator needs a LiDAR: a tiny one. -->
  <sensor class="lidar3d" name="lidar1">
    <pose_3d>0 0 0.75 0 0 0</pose_3d> <vert_nrays>2</vert_nrays>
    <vert_fov_degrees>10</vert_fov_degrees> <horz_nrays>16</horz_nrays>
    <sensor_period>0.1</sensor_period> <min_range>0.5</min_range> <max_range>60</max_range>
  </sensor>
</vehicle>
'''
CAM_OFFSET = np.array([0.1, 0.0, 0.6])


def write_tum(dst, pos, rot, ts):
    with open(dst, 'w') as f:
        densify._write(f, ts, pos(ts), rot(ts).as_quat(), '.7f', '.12f')


def write_worlds(world, out, variants):
    """One world XML per {name: list of lamps}."""
    tx = Textures(world.name, prefix=str(ROOT / TILE_DIR))
    for f in (TEXTURE_FILE, NORMAL_FILE):
        src = build_worlds.WORLDS / world.name / f
        if src.exists() and not (out / f).exists():
            (out / f).symlink_to(src)
    lamps = world.lamps
    for name, ls in variants.items():
        world.lamps = ls
        (out / f'{name}.world.xml').write_text(world.to_xml(textures=tx))
    world.lamps = lamps


def render(out, name, traj, cores):
    log = out / f'{name}.log'
    cmd = ['nice', '-n', '10', 'taskset', '-c', cores, GEN, str(out / f'{name}.world.xml'),
           '--trajectory', str(traj), '--trajectory-format', 'tum', '-o',
           str(out / f'{name}.rawlog'), '--noiseless']
    env = dict(os.environ, MVSIM_LIO_RIG=str(out / 'rig.xml'))
    with open(log, 'w') as f:
        r = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, env=env)
    if r.returncode != 0:
        sys.exit(f'{name}: generator failed, see {log}')
    return sorted((out / f'{name}_Images').glob('cam0_*.png'))


def to_linear(path):
    c = np.asarray(Image.open(path).convert('RGB'), dtype=np.float32) / 255.0
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def to_gray_levels(lin):
    """Linear RGB to sRGB gray levels (mean of the encoded channels)."""
    c = np.clip(lin, 0.0, 1.0)
    s = np.where(c <= 0.0031308, 12.92 * c, 1.055 * c ** (1 / 2.4) - 0.055)
    return 255.0 * s.mean(axis=-1)


def patches(img):
    h, w = (img.shape[0] // PATCH) * PATCH, (img.shape[1] // PATCH) * PATCH
    return img[:h, :w].reshape(h // PATCH, PATCH, w // PATCH, PATCH).mean(axis=(1, 3))


def active_sets(lamps, cam_pos):
    """The MAX_LAMPS lamps each camera position uses (distance minus range,
    ties to the first lamp, as MRPT)."""
    P = np.array([(lp.x, lp.y, lp.z) for lp in lamps])
    R = np.array([lp.range for lp in lamps])
    sets = []
    for c in cam_pos:
        score = np.linalg.norm(P - c, axis=1) - R
        sets.append(frozenset(np.argsort(score, kind='stable')[:MAX_LAMPS].tolist()))
    return sets


def plan(world, traj_name):
    """Without rendering: lamp switches along a whole trajectory, per 10 s."""
    tdir = build_worlds.WORLDS / world.name / 'trajectories'
    t, pos, rot = densify.spline(tdir / f'{traj_name}.tum')
    ts = np.arange(t[0], t[-1], 0.05)
    cams = pos(ts) + rot(ts).apply(CAM_OFFSET)
    sets = active_sets(world.lamps, cams)
    sw = np.array([len(s ^ p) // 2 for p, s in zip(sets[:-1], sets[1:])])
    per10 = np.add.reduceat(sw, np.arange(0, len(sw), 200))
    print(f'{world.name}/{traj_name}: {len(ts) / 20:.0f} s, {len(world.lamps)} lamps, '
          f'{int(sw.sum())} switches; per 10 s: {" ".join(str(int(v)) for v in per10)}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('world')
    ap.add_argument('traj')
    ap.add_argument('--plan', action='store_true',
                    help='only count the lamp switches along the trajectory (no rendering)')
    ap.add_argument('--t0', type=float, default=0.0, help='start [s] from the trajectory start')
    ap.add_argument('--duration', type=float, default=20.0)
    ap.add_argument('--out', default='/tmp/light_flicker')
    ap.add_argument('--cores', default='0-7')
    ap.add_argument('--keep', action='store_true', help='keep the rendered images')
    ap.add_argument('--root', default=str(ROOT), help='tree with the worlds/ (build_worlds.py --root)')
    a = ap.parse_args()
    build_worlds.set_root(a.root)

    world = load_world_module(a.world).make_world()
    if a.plan:
        plan(world, a.traj)
        return
    out = Path(a.out) / f'{a.world}_{a.traj}_{a.t0:g}'
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    (out / 'rig.xml').write_text(RIG)
    t, pos, rot = densify.spline(build_worlds.WORLDS / a.world / 'trajectories' / f'{a.traj}.tum')
    ts = t[0] + a.t0 + 0.005 * np.arange(int(round(a.duration / 0.005)) + 1)
    write_tum(out / 'segment.tum', pos, rot, ts[ts <= t[-1]])
    lamps = list(world.lamps)
    starts = range(0, len(lamps), MAX_LAMPS)
    groups = {f'g{k:02d}': lamps[i:i + MAX_LAMPS] for k, i in enumerate(starts)}
    write_worlds(world, out, dict(all=lamps, none=[], **groups))
    frames = {name: render(out, name, out / 'segment.tum', a.cores)
              for name in ['all', 'none', *groups]}
    n = min(len(f) for f in frames.values())
    tf = ts[0] + 0.05 * np.arange(n)
    sets = active_sets(lamps, pos(tf) + rot(tf).apply(CAM_OFFSET))

    # Missing light: the image with every lamp on minus the actual one.
    missing = []
    for k in range(n):
        base = to_linear(frames['none'][k])
        ref = base + sum(to_linear(frames[g][k]) - base for g in groups)
        e = to_gray_levels(ref) - to_gray_levels(to_linear(frames['all'][k]))
        missing.append(e.mean())

    # Switches: frame k again with the lamps of frame k-1 (and one frame
    # with no switch, to check that the selection here matches MVSim's).
    ks = [k for k in range(1, n) if sets[k] != sets[k - 1]]
    check = next((k for k in range(1, n) if sets[k] == sets[k - 1]), None)
    rows = []
    for k in ks + ([check] if check is not None else []):
        prev = sorted(sets[k - 1])
        write_worlds(world, out, {'cf': [lamps[i] for i in prev]})
        write_tum(out / 'frame.tum', pos, rot, tf[k] + np.array([0.0, 0.01, 0.02]))
        img = render(out, 'cf', out / 'frame.tum', a.cores)[0]
        j = to_gray_levels(to_linear(frames['all'][k])) - to_gray_levels(to_linear(img))
        shutil.rmtree(out / 'cf_Images')
        if k == check:
            print(f'  selection check (frame {k}, no switch): max |difference| '
                  f'{np.abs(j).max():.1f} gray levels (0 expected)')
            continue
        pj = np.abs(patches(j))
        changed = sorted(sets[k] ^ sets[k - 1])
        rows.append((k, tf[k] - t[0], pj.max(), j.mean(), (np.abs(j) > 4).mean(), changed))
    print(f'{a.world}/{a.traj} t0={a.t0:g} s: {n} frames, {len(lamps)} lamps, '
          f'{len(rows)} switches')
    print(f'  missing light: mean {np.mean(missing):.2f}, max {np.max(missing):.2f} gray levels '
          f'(image mean)')
    if rows:
        pm = np.array([r[2] for r in rows])
        im = np.abs([r[3] for r in rows])
        ar = np.array([r[4] for r in rows])
        print(f'  switch jumps: 16x16 patch max {pm.max():.1f} (median {np.median(pm):.1f}), '
              f'image mean max {im.max():.2f}, area > 4 levels max {100 * ar.max():.1f}% '
              f'(median {100 * np.median(ar):.2f}%)')
        for r in sorted(rows, key=lambda r: -r[2])[:5]:
            print(f'    t={r[1]:.2f} s: patch {r[2]:.1f}, image {r[3]:+.2f}, '
                  f'area {100 * r[4]:.1f}%, lamps {r[5]}')
    np.savez(out / 'metrics.npz', missing=missing, rows=np.array([r[:5] for r in rows]))
    if not a.keep:
        for name in ['all', 'none', *groups]:
            shutil.rmtree(out / f'{name}_Images', ignore_errors=True)
            (out / f'{name}.rawlog').unlink(missing_ok=True)


if __name__ == '__main__':
    main()
