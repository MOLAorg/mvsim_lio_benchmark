#!/usr/bin/env python3
"""YouTube title and description of each sequence video (tools/video/make_video.py).

Reads the worlds and trajectory statistics of this repository and, from the rendered
camera variant in DATA, <world>/<traj>/<variant>.gt.yaml (sensors) and
<variant>.gnss_rtk.gnss.txt (share of epochs with a fix). Writes
tools/video/videos.json: {playlist, videos: [{sequence, file, title, description, url}]},
keeping the playlist and video URLs already there (filled in after uploading; they become
the video links of the docs, tools/make_docs.py).

Usage: tools/video/youtube_meta.py DATA
"""
import argparse
import json
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import make_video as mv  # noqa: E402

TITLE_MAX = 100  # YouTube limits
DESCRIPTION_MAX = 5000


def gnss_phrase(path):
    """Fix availability of the RTK receiver along the sequence."""
    if not path.exists():
        return ''
    rows = [line.split() for line in path.read_text().splitlines() if not line.startswith('#')]
    q = [r[2] for r in rows if len(r) > 2]
    share = {k: sum(x == k for x in q) / max(len(q), 1)
             for k in ('rtk_fixed', 'rtk_float', 'single')}
    fix = sum(share.values())
    if fix < 0.005:
        return 'no fix along the whole sequence (no open sky).'
    if share['rtk_fixed'] > 0.995:
        return 'RTK fixed along the whole sequence.'
    names = {'rtk_fixed': 'RTK fixed', 'rtk_float': 'RTK float', 'single': 'single point'}
    kinds = ', '.join(f'{names[k]} {100 * s:.0f}%' for k, s in share.items() if s >= 0.005)
    if fix > 0.995:
        return f'a fix along the whole sequence ({kinds}).'
    return f'a fix {100 * fix:.0f}% of the time ({kinds}), outages where the sky is hidden.'


def meta(data, world, traj, stats, sensors):
    carrier = mv.CARRIERS.get(stats['platform'], stats['platform'])
    title = f'{mv.DATASET_NAME} · {world}/{traj} · {carrier} · LiDAR, cameras, IMU, GNSS'
    if len(title) > TITLE_MAX:
        title = f'{mv.DATASET_NAME} · {world}/{traj} · {carrier}'
    seq = data / world / traj
    gnss = gnss_phrase(seq / f'{mv.VARIANT}.gnss_rtk.gnss.txt')
    links = {name: url for name, url in mv.LINKS if 'TBD' not in url}
    d = [f'{world} / {traj}: one sequence of {mv.DATASET_NAME}, a simulated benchmark for LiDAR, '
         'visual-inertial and GNSS odometry and SLAM with exact ground truth, made with the MVSim '
         'simulator. Real time, 20 fps.',
         '',
         f'World: {mv.world_description(world)}',
         f'Trajectory: {stats["description"]}. {carrier}, {mv.fmt_duration(stats["duration"])}, '
         f'{stats["length"]:.0f} m, up to {stats["vmax"]:.1f} m/s.']
    if gnss:
        d.append(f'GNSS: {gnss}')
    d += ['',
          f'Sensors (variant {mv.VARIANT}: realistic noise, rolling-shutter LiDAR):']
    d += [f'- {line}' for line in sensors]
    d += ['',
          'In the video: the stereo pair and the fisheye camera (top); the LiDAR scan from a chase '
          'camera and the simulated world with a top-view map (bottom); the IMU over the last 10 s, '
          'and the GNSS solutions with their reported sigma and their horizontal error (right).',
          '']
    d += [f'{name}: https://{url}' for name, url in links.items()]
    d += ['', '#SLAM #LiDAR #Robotics']
    text = '\n'.join(d)
    for c in '<>':  # not allowed by YouTube
        text = text.replace(c, ' ')
        title = title.replace(c, ' ')
    if len(text) > DESCRIPTION_MAX:
        raise SystemExit(f'{world}/{traj}: description too long ({len(text)})')
    return {'sequence': f'{world}/{traj}', 'file': f'{world}_{traj}.mp4', 'title': title,
            'description': text}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('data', type=Path, help='root of the rendered camera variant')
    a = ap.parse_args()
    path = Path(__file__).resolve().parent / 'videos.json'
    old = json.loads(path.read_text()) if path.exists() else {'playlist': '', 'videos': []}
    urls = {e['sequence']: e.get('url', '') for e in old['videos']}
    out = []
    sensors = None
    for f in sorted(mv.ROOT.glob('worlds/*/trajectories/stats.json')):
        world = f.parent.parent.name
        for traj, stats in json.loads(f.read_text()).items():
            if not isinstance(stats, dict):
                continue
            gty = a.data / world / traj / f'{mv.VARIANT}.gt.yaml'
            if not gty.exists():
                continue
            if sensors is None:
                sensors = mv.sensor_lines(yaml.safe_load(gty.read_text()))
            m = meta(a.data, world, traj, stats, sensors)
            m['url'] = urls.get(m['sequence'], '')
            out.append(m)
    path.write_text(json.dumps({'playlist': old.get('playlist', ''), 'videos': out}, indent=1,
                               ensure_ascii=False) + '\n')
    print(f'{path}: {len(out)} videos')


if __name__ == '__main__':
    main()
