#!/usr/bin/env python3
"""Packs trajectories into a benchmark submission ZIP file, then checks it.

Inputs are `<world>__<traj>.tum` files or folders that hold them. With --runs, the trajectories
come instead from the layout of run_lio.py: <runs>/<variant>/<world>__<traj>/<method>.tum.
The stamps must already be seconds of the dataset clock (SUBMISSION.md).

Usage:
  make_submission.py -o submission.zip results/            # folder of <world>__<traj>.tum
  make_submission.py -o submission.zip --runs ~/mvsim_lio_eval/runs \\
      --variant os1_32-real-rolling --method mola_lio
"""

import argparse
import sys
import zipfile
from pathlib import Path

import submission


def collect(inputs):
    """Map slug -> file of the <world>__<traj>.tum files among the inputs."""
    files = {}
    for inp in map(Path, inputs):
        found = sorted(inp.glob('*.tum')) if inp.is_dir() else [inp]
        for f in found:
            m = submission.NAME_RE.match(f.name)
            if not m:
                print(f'skipped {f}: not named <world>__<traj>.tum', file=sys.stderr)
                continue
            if m.group(1) in files:
                sys.exit(f'two files for {m.group(1)}: {files[m.group(1)]} and {f}')
            files[m.group(1)] = f
    return files


def collect_runs(runs, variant, method):
    return {
        d.name: d / f'{method}.tum'
        for d in sorted((Path(runs) / variant).iterdir())
        if (d / f'{method}.tum').exists() and '__' in d.name
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('inputs', nargs='*', help='<world>__<traj>.tum files or folders of them')
    ap.add_argument('-o', '--output', required=True, help='ZIP file to write')
    ap.add_argument('--runs', help='runs folder of run_lio.py (with --variant and --method)')
    ap.add_argument('--variant')
    ap.add_argument('--method')
    ap.add_argument('--readme', help='text file stored as README.txt (method, settings, notes)')
    ap.add_argument('--sequences', help='TSV with slug, t_start, t_end (default: the public split)')
    ap.add_argument('--no-check', action='store_true', help='do not check the result')
    a = ap.parse_args()
    if a.runs:
        if not (a.variant and a.method):
            ap.error('--runs needs --variant and --method')
        files = collect_runs(a.runs, a.variant, a.method)
    else:
        if not a.inputs:
            ap.error('give trajectory files or folders, or --runs')
        files = collect(a.inputs)
    if not files:
        sys.exit('no <world>__<traj>.tum trajectory found')
    with zipfile.ZipFile(a.output, 'w', zipfile.ZIP_DEFLATED) as zf:
        for slug, f in sorted(files.items()):
            zf.write(f, f'{slug}.tum')
        if a.readme:
            zf.write(a.readme, 'README.txt')
    print(f'{a.output}: {len(files)} trajectories')
    if a.no_check:
        return 0
    seqs = submission.load_sequences(a.sequences) if a.sequences else submission.public_sequences()
    report = submission.validate_path(a.output, seqs)
    for e in report.errors:
        print(f'ERROR    {e}')
    for w in report.warnings:
        print(f'warning  {w}')
    print(('OK' if report.ok else 'REJECTED') + f': {len(report.files)} of {len(seqs)} sequences.')
    return 0 if report.ok else 1


if __name__ == '__main__':
    sys.exit(main())
