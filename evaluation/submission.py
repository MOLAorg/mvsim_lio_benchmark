#!/usr/bin/env python3
"""Checks of a benchmark submission: one ZIP file with one TUM trajectory per test sequence.

The benchmark server runs this code on every upload (it needs no ground truth), and so does
check_submission.py, so a ZIP file that passes here passes there. Format: SUBMISSION.md.

A sequence is anything with `slug` (`<world>__<traj>`), `t_start` and `t_end` (the span of
its stamps, in seconds of the dataset clock): see public_sequences() and load_sequences().
"""

import csv
import json
import re
import stat
import zipfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

BENCH = Path(__file__).resolve().parents[1]
NAME_RE = re.compile(r'^([a-z0-9_]+__[a-z0-9_]+)\.tum$')
MIN_POSES = 10
MAX_POSES = 2_000_000


@dataclass
class Report:
    """Result of checking a submission: the ZIP member of each sequence, warnings and errors."""

    files: dict = field(default_factory=dict)
    warnings: list = field(default_factory=list)
    errors: list = field(default_factory=list)

    @property
    def ok(self):
        return not self.errors

    def as_dict(self):
        return {'files': self.files, 'warnings': self.warnings, 'errors': self.errors}


@dataclass(frozen=True)
class ZipLimits:
    max_zip_bytes: int = 100 * 2**20
    max_entries: int = 200
    max_member_bytes: int = 200 * 2**20
    max_total_bytes: int = 500 * 2**20
    max_ratio: float = 200.0


@dataclass(frozen=True)
class Sequence:
    slug: str
    t_start: float
    t_end: float
    length_m: float = float('nan')


def zip_members(zf, report, limits=ZipLimits()):
    """The regular files of a ZIP file that pass the safety checks. Problems go to the report.
    Nothing is extracted to disk, and zipfile never reads past a member's declared size, so
    these limits bound memory use."""
    infos = zf.infolist()
    if len(infos) > limits.max_entries:
        report.errors.append(f'{len(infos)} entries in the ZIP file, at most {limits.max_entries}.')
        return []
    members = []
    total = 0
    for info in infos:
        name = info.filename
        if info.is_dir():
            continue
        if stat.S_ISLNK(info.external_attr >> 16):
            report.errors.append(f'{name}: links are not allowed.')
            continue
        parts = name.split('/')
        if name.startswith('/') or '\\' in name or '..' in parts or '' in parts:
            report.errors.append(f'{name}: names must be relative paths without "..".')
            continue
        if info.file_size > limits.max_member_bytes:
            report.errors.append(f'{name}: larger than {limits.max_member_bytes // 2**20} MB.')
            continue
        if info.compress_size and info.file_size / info.compress_size > limits.max_ratio:
            report.errors.append(f'{name}: compression ratio above {limits.max_ratio:.0f}.')
            continue
        total += info.file_size
        members.append(info)
    if total > limits.max_total_bytes:
        report.errors.append(
            f'{total // 2**20} MB uncompressed, at most {limits.max_total_bytes // 2**20} MB.'
        )
        return []
    return members


def read_tum(data, max_rows=MAX_POSES):
    """Parses a TUM trajectory (t x y z qx qy qz qw per line, # comments) into an (N, 8) array,
    sorted by stamp, without duplicate stamps (as eval_traj.py reads it) and with normalized
    quaternions. Raises ValueError with a message for the participant."""
    try:
        text = data.decode('ascii')
    except UnicodeDecodeError:
        raise ValueError('not plain ASCII text') from None
    lines = [ln for ln in text.splitlines() if ln.strip() and not ln.lstrip().startswith('#')]
    if not lines:
        raise ValueError('no poses')
    if len(lines) > max_rows:
        raise ValueError(f'{len(lines)} poses, at most {max_rows}')
    try:
        poses = np.loadtxt(lines, ndmin=2, dtype=float)
    except ValueError as e:
        raise ValueError(f'not a table of numbers ({e})') from None
    if poses.shape[1] != 8:
        raise ValueError(f'{poses.shape[1]} columns, 8 expected (t x y z qx qy qz qw)')
    if not np.isfinite(poses).all():
        raise ValueError('non-finite values')
    norms = np.linalg.norm(poses[:, 4:8], axis=1)
    if np.any(np.abs(norms - 1.0) > 1e-2):
        raise ValueError('quaternions not normalized (norm off by more than 0.01)')
    poses[:, 4:8] /= norms[:, None]
    poses = poses[np.argsort(poses[:, 0], kind='stable')]
    _, idx = np.unique(poses[:, 0], return_index=True)
    return poses[idx]


def validate(zf, sequences, max_poses=MAX_POSES, limits=ZipLimits()):
    """Report of an open zipfile.ZipFile against the sequences of a split."""
    report = Report()
    by_slug = {s.slug: s for s in sequences}
    members = zip_members(zf, report, limits)
    folders = set()
    for info in members:
        parts = info.filename.split('/')
        if len(parts) > 2 or not parts[-1].endswith('.tum'):
            continue
        m = NAME_RE.match(parts[-1])
        if not m or m.group(1) not in by_slug:
            report.warnings.append(f'{info.filename}: not a sequence of this split, ignored.')
            continue
        slug = m.group(1)
        if slug in report.files:
            report.errors.append(f'{slug}: more than one file.')
            continue
        folders.add(parts[0] if len(parts) == 2 else '')
        try:
            poses = read_tum(zf.read(info), max_poses)
        except Exception as e:  # noqa: BLE001 (any problem of the member is reported)
            report.errors.append(f'{info.filename}: {e}')
            continue
        seq = by_slug[slug]
        t = poses[:, 0]
        inside = int(((t >= seq.t_start) & (t <= seq.t_end)).sum())
        if inside < MIN_POSES:
            report.errors.append(
                f'{info.filename}: {inside} poses with stamps in the sequence '
                f'({seq.t_start:.2f} to {seq.t_end:.2f} s), at least {MIN_POSES} needed. '
                'Stamps are seconds of the dataset clock.'
            )
            continue
        report.files[slug] = info.filename
    if len(folders) > 1:
        report.errors.append(
            'Trajectories must be at the root of the ZIP or all inside one folder.'
        )
    if not report.files and not report.errors:
        report.errors.append(
            'No trajectory for any sequence of this split (names: <world>__<traj>.tum).'
        )
    missing = [s.slug for s in sequences if s.slug not in report.files]
    if missing and report.files:
        report.warnings.append(
            f'{len(missing)} sequences without a trajectory, scored as failures: '
            + ', '.join(missing)
        )
    return report


def validate_path(path, sequences, max_poses=MAX_POSES, limits=ZipLimits()):
    """Report of a ZIP file on disk: its size, then validate()."""
    path = Path(path)
    try:
        size = path.stat().st_size
        if size > limits.max_zip_bytes:
            return Report(
                errors=[
                    f'{size // 2**20} MB compressed, at most {limits.max_zip_bytes // 2**20} MB.'
                ]
            )
        with zipfile.ZipFile(path) as zf:
            return validate(zf, sequences, max_poses, limits)
    except (zipfile.BadZipFile, OSError, EOFError) as e:
        return Report(errors=[f'Not a valid ZIP file ({e}).'])


def load_sequences(path):
    """Sequences of a split from a TSV file with the columns slug, t_start and t_end (others
    ignored), such as the sequences.tsv of a test set."""
    with open(path, newline='') as f:
        return [
            Sequence(
                r['slug'], float(r['t_start']), float(r['t_end']), float(r.get('length_m') or 'nan')
            )
            for r in csv.DictReader(f, delimiter='\t')
        ]


def public_sequences(repo=BENCH):
    """The public sequences of this repository (hosted worlds), from their trajectory knots."""
    out = []
    for world_dir in sorted((Path(repo) / 'worlds').iterdir()):
        stats_file = world_dir / 'trajectories' / 'stats.json'
        if not stats_file.exists():
            continue
        if re.search(r'^HOSTED\s*=\s*False', (world_dir / 'world.py').read_text(), re.M):
            continue
        for traj, st in json.loads(stats_file.read_text()).items():
            t = np.loadtxt(world_dir / 'trajectories' / f'{traj}.tum', comments='#', usecols=0)
            out.append(
                Sequence(
                    f'{world_dir.name}__{traj}', float(t[0]), float(t[-1]), float(st['length'])
                )
            )
    return out
