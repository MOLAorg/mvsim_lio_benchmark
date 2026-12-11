import io
import sys
import zipfile
from pathlib import Path

import numpy as np

EVAL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(EVAL))
sys.path.insert(0, str(EVAL.parent / 'tools'))

from mvsim_lio import densify  # noqa: E402

BENCH = EVAL.parent


def knots(slug):
    world, traj = slug.split('__')
    return BENCH / 'worlds' / world / 'trajectories' / f'{traj}.tum'


def gt_poses(slug, dt=0.1):
    """Poses of a public sequence's ground truth every dt seconds (TUM rows)."""
    t, pos, rot = densify.spline(knots(slug))
    ts = np.arange(t[0], t[-1], dt)
    return np.column_stack([ts, pos(ts), rot(ts).as_quat()])


def tum_bytes(poses):
    buf = io.StringIO()
    np.savetxt(buf, poses, fmt='%.9f')
    return buf.getvalue().encode()


def make_zip(files, folder=''):
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, 'w', zipfile.ZIP_DEFLATED) as zf:
        for name, data in files.items():
            zf.writestr(folder + name, data)
    return buf.getvalue()
