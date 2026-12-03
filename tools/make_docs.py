#!/usr/bin/env python3
"""Regenerates the documentation derived from the worlds and the data:

  worlds/<name>/README.md          per-world description and trajectory table
  README.md                        the tables between <!-- BEGIN x --> / <!-- END x -->
                                   markers (worlds, sequences, gallery, manifest,
                                   validation; worlds whose world.py has
                                   HOSTED = False go to the extra_worlds table only)
  hf/README.md                     the sequences table (dataset card)
  MANIFEST.tsv, SHA256SUMS         every generated file: size and sha256
                                   (only with --manifest; hashing takes a while)

Video links (a column of the sequence tables, once any is set) come from
tools/video/videos.json (see tools/video/youtube_meta.py).

Usage: tools/make_docs.py [--manifest] [--data /mnt/datasets/mvsim_lio_benchmark]
"""
import argparse
import hashlib
import json
import re
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tools'))

from build_worlds import load_world_module  # noqa: E402

VIDEOS = ROOT / 'tools' / 'video' / 'videos.json'


def load_videos():
    """({world/traj: url}, playlist url) of the sequence videos."""
    if not VIDEOS.exists():
        return {}, ''
    v = json.loads(VIDEOS.read_text())
    return {e['sequence']: e['url'] for e in v['videos'] if e.get('url')}, v.get('playlist', '')


VARIANT_ORDER = ['os1_32-clean-global', 'os1_32-clean-rolling', 'os1_32-noisy-global',
                 'os1_32-noisy-rolling', 'os1_32-real-global', 'os1_32-real-rolling',
                 'vlp16-noisy-rolling']


def world_names():
    return sorted(p.parent.name for p in (ROOT / 'worlds').glob('*/world.py'))


def first_paragraph(doc):
    return ' '.join(doc.strip().split('\n\n')[0].split())


def describe(name):
    mod = load_world_module(name)
    w = mod.make_world()
    stats = json.loads((ROOT / 'worlds' / name / 'trajectories' / 'stats.json').read_text())
    x0, x1, y0, y1 = w.extent
    doc = first_paragraph(mod.__doc__)
    head, _, rest = doc.partition(': ')
    desc = rest or doc
    desc = desc[:1].upper() + desc[1:]
    return dict(name=name, doc=desc, size=f'{x1 - x0:.0f} x {y1 - y0:.0f} m',
                prims=w.n_prims, stats=stats, mod=mod, hosted=getattr(mod, 'HOSTED', True))


def fmt_dur(s):
    return f'{int(s // 60)}:{int(round(s % 60)):02d}'


def world_readme(d, videos):
    name = d['name']
    # Only the worlds with videos get the video column.
    videos = {k: v for k, v in videos.items() if k.startswith(name + '/')}
    shots = sorted((ROOT / 'worlds' / name).glob('screenshot*.png'))
    lines = [f'# {name}', '', d['doc'], '',
             f'Extent of the plotted area: {d["size"]}; {d["prims"]} ray-traced primitives.', '']
    if not d['hosted']:
        lines += ['The data of this world is not part of the hosted set: render it with the commands below.', '']
    if hasattr(d['mod'], 'moving_blocks'):
        lines += ['Sequences of this world have moving vehicles (`tools/mvsim_lio/traffic.py`): rendering needs '
                  'an MVSim whose `mvsim-dataset-gen` has `--moving-block`.', '']
    for s in shots:
        lines.append(f'![{name} {s.stem}]({s.name})')
    lines += ['', '![trajectories](trajectories.png)', '',
              '| trajectory | carrier | duration | length | max speed | max pitch / roll | z range | description |'
              + (' video |' if videos else ''),
              '|---|---|---|---|---|---|---|---|' + ('---|' if videos else '')]
    for t, s in d['stats'].items():
        lines.append(f'| `{t}` | {s["platform"]} | {fmt_dur(s["duration"])} | {s["length"]:.0f} m | '
                     f'{s["vmax"]:.1f} m/s | {s["pitch_max_deg"]:.0f} / {s["roll_max_deg"]:.0f} deg | '
                     f'{s["z_range"]:.1f} m | {s["description"]} |' + video_cell(videos, f'{name}/{t}'))
    lines += ['', 'Regenerate only this world:', '', '```bash',
              f'tools/build_worlds.py {name}', f'tools/generate.py --worlds {name}', '```', '']
    (ROOT / 'worlds' / name / 'README.md').write_text('\n'.join(lines))


def video_cell(videos, seq):
    """The video column of a table row (none without any video link)."""
    if not videos:
        return ''
    return f' [video]({videos[seq]}) |' if seq in videos else ' |'


def replace_block(text, key, body):
    pat = re.compile(rf'(<!-- BEGIN {key} -->\n).*?(<!-- END {key} -->)', re.S)
    if not pat.search(text):
        raise KeyError(key)
    return pat.sub(lambda m: m.group(1) + body.rstrip() + '\n' + m.group(2), text)


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 22), b''):
            h.update(chunk)
    return h.hexdigest()


def human(n):
    # SI units (1 GB = 1e9 bytes), as hosting quotas are stated.
    for u in ('B', 'KB', 'MB', 'GB', 'TB'):
        if n < 1000 or u == 'TB':
            return f'{n:.1f} {u}' if u != 'B' else f'{n} B'
        n /= 1000.0


def fmt_count(n):
    for unit, div in (('billion', 1e9), ('million', 1e6), ('thousand', 1e3)):
        if n >= div:
            return f'{n / div:.2f} {unit}'
    return str(n)


def totals_block(descs, data):
    """Aggregated figures: trajectories, carriers, and what the rawlogs hold."""
    trajs = [s for d in descs for s in d['stats'].values()]
    km = sum(s['length'] for s in trajs) / 1000
    hours = sum(s['duration'] for s in trajs) / 3600
    carriers = sorted({s['platform'] for s in trajs})
    per = {}
    for f in sorted(data.glob('*/*/*.counts.json')):
        v = f.name[:-len('.counts.json')]
        c = json.loads(f.read_text())
        acc = per.setdefault(v, {'rawlogs': 0, 'sweeps': 0, 'points': 0, 'imu': 0,
                                 'images': 0, 'gnss': 0})
        acc['rawlogs'] += 1
        for k in ('sweeps', 'points', 'imu'):
            acc[k] += c[k]
        acc['images'] += sum(c.get('images', {}).values())
        acc['gnss'] += sum(c.get('gnss', {}).values())
    order = [v for v in VARIANT_ORDER if v in per] + sorted(set(per) - set(VARIANT_ORDER))
    size = 0
    if (ROOT / 'MANIFEST.tsv').exists():
        size = sum(int(line.split('\t')[1]) for line in
                   (ROOT / 'MANIFEST.tsv').read_text().splitlines()[1:])
    rows = ['| | |', '|---|---|',
            f'| worlds | {len(descs)} |',
            f'| trajectories | {len(trajs)}, of {len(carriers)} carriers ({", ".join(carriers)}) |',
            f'| trajectory length | {km:.1f} km ({hours:.2f} h) per variant |',
            f'| sensor variants | {len(order)} |']
    if per:
        n_seq = sum(per[v]['rawlogs'] for v in order)
        rows += [
            f'| rendered sequences | {n_seq} ({km * len(order):.0f} km, '
            f'{hours * len(order):.1f} h of sensor data) |',
            f'| LiDAR sweeps | {fmt_count(sum(per[v]["sweeps"] for v in order))} |',
            f'| LiDAR points | {fmt_count(sum(per[v]["points"] for v in order))} |',
            f'| IMU samples | {fmt_count(sum(per[v]["imu"] for v in order))} |']
        cams = [v for v in order if per[v]['images']]
        if cams:
            rows += [
                f'| camera images | {fmt_count(sum(per[v]["images"] for v in cams))} '
                f'({", ".join(f"`{v}`" for v in cams)}) |',
                f'| GNSS epochs | {fmt_count(sum(per[v]["gnss"] for v in cams))} |']
    if size:
        rows.append(f'| data size | {human(size)} |')
    if per:
        rows += ['', 'Per variant:', '',
                 '| variant | sequences | LiDAR sweeps | LiDAR points | points per sweep | IMU samples |',
                 '|---|---|---|---|---|---|']
        for v in order:
            c = per[v]
            rows.append(f'| `{v}` | {c["rawlogs"]} | {c["sweeps"]:,} | {fmt_count(c["points"])} | '
                        f'{c["points"] / max(c["sweeps"], 1):,.0f} | {c["imu"]:,} |')
    return '\n'.join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--manifest', action='store_true')
    ap.add_argument('--rehash', action='store_true',
                    help='with --manifest: hash every file (else files listed in the current '
                         'MANIFEST.tsv with the same size keep their checksum)')
    ap.add_argument('--data', default='/mnt/datasets/mvsim_lio_benchmark')
    a = ap.parse_args()
    data = Path(a.data)
    descs = [describe(n) for n in world_names()]
    videos, playlist = load_videos()
    for d in descs:
        world_readme(d, videos)
    # Worlds outside the hosted set get a table of their own and stay out of
    # the tables and totals of the data.
    extra = [d for d in descs if not d['hosted']]
    descs = [d for d in descs if d['hosted']]

    readme = (ROOT / 'README.md').read_text()
    rows = ['| world | geometry and what it stresses | size | trajectories (carrier, duration) |',
            '|---|---|---|---|']
    for d in extra:
        tr = '<br>'.join(f'`{t}` ({s["platform"]}, {fmt_dur(s["duration"])}, {s["length"]:.0f} m)'
                         for t, s in d['stats'].items())
        rows.append(f'| [{d["name"]}](worlds/{d["name"]}/README.md) | {d["doc"]} | {d["size"]} | {tr} |')
    readme = replace_block(readme, 'extra_worlds', '\n'.join(rows))
    # Worlds table
    rows = ['| world | geometry and what it stresses | size | trajectories (carrier, duration) |',
            '|---|---|---|---|']
    for d in descs:
        tr = '<br>'.join(f'`{t}` ({s["platform"]}, {fmt_dur(s["duration"])}, {s["length"]:.0f} m)'
                         for t, s in d['stats'].items())
        rows.append(f'| [{d["name"]}](worlds/{d["name"]}/README.md) | {d["doc"]} | {d["size"]} | {tr} |')
    readme = replace_block(readme, 'worlds', '\n'.join(rows))
    # Gallery: first screenshot + trajectory plot per world
    g = []
    for d in descs:
        g.append(f'### {d["name"]}\n')
        g.append(f'<img src="worlds/{d["name"]}/screenshot.png" width="49%"> '
                 f'<img src="worlds/{d["name"]}/trajectories.png" width="40%">\n')
    readme = replace_block(readme, 'gallery', '\n'.join(g))
    # Sequences table with motion statistics
    rows = ['| sequence | carrier | duration | length | max speed | max yaw rate | max pitch / roll | z range |'
            + (' video |' if videos else ''),
            '|---|---|---|---|---|---|---|---|' + ('---|' if videos else '')]
    total = 0.0
    for d in descs:
        for t, s in d['stats'].items():
            total += s['duration']
            rows.append(f'| `{d["name"]}/{t}` | {s["platform"]} | {fmt_dur(s["duration"])} | '
                        f'{s["length"]:.0f} m | {s["vmax"]:.1f} m/s | {s["yawrate_max_deg"]:.0f} deg/s | '
                        f'{s["pitch_max_deg"]:.0f} / {s["roll_max_deg"]:.0f} deg | {s["z_range"]:.1f} m |'
                        + video_cell(videos, f'{d["name"]}/{t}'))
    if videos:
        rows.append('\nVideos: the cameras, the LiDAR, the IMU and the GNSS of each sequence in real time '
                    '(4K, camera variant)' + (f'; all of them in [this playlist]({playlist})' if playlist
                                              else '') + '.')
    card = (ROOT / 'hf' / 'README.md').read_text()
    (ROOT / 'hf' / 'README.md').write_text(replace_block(card, 'sequences', '\n'.join(rows)))
    rows.append(f'\nTotal: {sum(len(d["stats"]) for d in descs)} trajectories, '
                f'{total / 60:.0f} minutes, per sensor variant.')
    readme = replace_block(readme, 'sequences', '\n'.join(rows))

    if a.manifest:
        # .tar: camera images; .yaml and .txt: calibration, GNSS and IMU bias ground truth,
        # renderer of the camera variant.
        files = sorted(p for p in data.glob('*/*/*') if p.is_file() and p.suffix in
                       ('.rawlog', '.tum', '.log', '.json', '.tar', '.yaml', '.txt')
                       and not p.relative_to(data).parts[0].startswith('.'))
        known = {}
        if not a.rehash and (ROOT / 'MANIFEST.tsv').exists():
            for line in (ROOT / 'MANIFEST.tsv').read_text().splitlines()[1:]:
                path, size, h = line.split('\t')
                known[(path, int(size))] = h

        def file_hash(p):
            return known.get((str(p.relative_to(data)), p.stat().st_size)) or sha256(p)

        with ThreadPoolExecutor(max_workers=16) as ex:
            hashes = list(ex.map(file_hash, files))
        with open(ROOT / 'MANIFEST.tsv', 'w') as f:
            f.write('path\tbytes\tsha256\n')
            for p, h in zip(files, hashes):
                f.write(f'{p.relative_to(data)}\t{p.stat().st_size}\t{h}\n')
        with open(ROOT / 'SHA256SUMS', 'w') as f:
            for p, h in zip(files, hashes):
                f.write(f'{h}  {p.relative_to(data)}\n')
    if (ROOT / 'MANIFEST.tsv').exists():
        per = {}
        for line in (ROOT / 'MANIFEST.tsv').read_text().splitlines()[1:]:
            path, size, _ = line.split('\t')
            w = path.split('/')[0]
            n, b, r = per.get(w, (0, 0, 0))
            per[w] = (n + 1, b + int(size), r + (1 if path.endswith('.rawlog') else 0))
        rows = ['| world | rawlogs | files | size |', '|---|---|---|---|']
        for w, (n, b, r) in sorted(per.items()):
            rows.append(f'| {w} | {r} | {n} | {human(b)} |')
        tb = sum(v[1] for v in per.values())
        rows.append(f'| **total** | {sum(v[2] for v in per.values())} | '
                    f'{sum(v[0] for v in per.values())} | **{human(tb)}** |')
        readme = replace_block(readme, 'manifest', '\n'.join(rows))
    # Generation time, from the generator logs
    gt = {}
    ncores = {}
    for log in sorted(data.glob('*/*/*.gen.log')):
        text = log.read_text()
        m = re.search(r'wall time ([0-9.]+) s', text[-300:])
        if not m:
            continue
        w, t = log.parent.parent.name, log.parent.name
        v = log.name[:-len('.gen.log')]
        c = re.search(r'taskset -c (\d+)-(\d+)', text[:300])
        if c:
            ncores.setdefault(v, []).append(int(c.group(2)) - int(c.group(1)) + 1)
        dur = next(d['stats'][t]['duration'] for d in descs if d['name'] == w)
        gt.setdefault(w, {}).setdefault(v, []).append((float(m.group(1)), dur))
    if gt:
        # Cells whose generator logs are gone (first release) keep their
        # previous values.
        old_cells = {}
        m = re.search(r'<!-- BEGIN gentime -->\n(.*?)<!-- END gentime -->', readme, re.S)
        header = []
        for line in (m.group(1).splitlines() if m else []):
            cells = [c.strip() for c in line.strip('|').split('|')]
            if line.startswith('| world |'):
                header = [c.split()[0] for c in cells[1:]]
            elif line.startswith('| ') and header:
                old_cells[cells[0]] = dict(zip(header, cells[1:]))
        variants = list(VARIANT_ORDER)
        # Most common core count of each variant's jobs (8 for the first
        # release, whose logs are gone).
        cores = {v: max(set(n), key=n.count) for v, n in ncores.items()}
        rows = ['Generation speed (simulated seconds per wall-clock second; cores per job in '
                'each column, Xeon E5-2696 v4 at 2.2 GHz, on a shared machine), '
                'per world and variant:', '',
                '| world | ' + ' | '.join(f'{v} ({cores.get(v, 8)} cores)' for v in variants)
                + ' |', '|---|' + '---|' * len(variants)]
        for w in sorted(set(gt) | set(old_cells)):
            cells = []
            for v in variants:
                runs = gt.get(w, {}).get(v, [])
                cells.append(f'{sum(r[1] for r in runs) / sum(r[0] for r in runs):.1f}x'
                             if runs else old_cells.get(w, {}).get(v, ''))
            rows.append(f'| {w} | ' + ' | '.join(cells) + ' |')
        readme = replace_block(readme, 'gentime', '\n'.join(rows))
    vfile = data / 'validation' / 'summary.json'
    if vfile.exists():
        res = json.loads(vfile.read_text())
        # The table shows the two variants validated for every sequence; other
        # variants validated for single files stay in summary.json.
        variants = ['os1_32-clean-global', 'os1_32-noisy-rolling']
        rows = ['| sequence | ' + ' | '.join(f'{v}: APE SE(3) / drift' for v in variants) + ' |',
                '|---|' + '---|' * len(variants)]
        seqs = sorted({'/'.join(k.split('/')[:2]) for k in res})
        for s in seqs:
            cells = []
            for v in variants:
                r = res.get(f'{s}/{v}')
                if not r:
                    cells.append('')
                elif 'error' in r:
                    cells.append(r['error'])
                else:
                    cells.append(f'{r["ape_se3"]:.2f} m / {r["drift_pct"]:.2f} %')
            rows.append(f'| `{s}` | ' + ' | '.join(cells) + ' |')
        readme = replace_block(readme, 'validation', '\n'.join(rows))
    readme = replace_block(readme, 'totals', totals_block(descs, data))
    (ROOT / 'README.md').write_text(readme)


if __name__ == '__main__':
    main()
