import math

import numpy as np
from conftest import gt_poses, knots

import eval_traj

SLUG = 'office__walk'


def write_estimate(tmp_path, poses):
    p = tmp_path / 'est.tum'
    np.savetxt(p, poses, fmt='%.9f')
    return p


def noisy(poses, seed=0):
    rng = np.random.default_rng(seed)
    out = poses.copy()
    out[:, 1:4] += rng.normal(0, 0.01, out[:, 1:4].shape)
    return out


def test_default_keys_unchanged(tmp_path):
    r = eval_traj.score('office', 'walk', write_estimate(tmp_path, noisy(gt_poses(SLUG))))
    assert set(r) == {
        'n_poses',
        'coverage',
        'length_m',
        'len_ratio',
        'ape',
        'ape_max',
        'ape_z',
        'ape_rot',
        'drift_pct',
        'rte10',
        'rre10',
        'rte50',
    }
    assert eval_traj.classify(r) == 'ok' and r['ape'] < 0.05


def test_rte_curve(tmp_path):
    r = eval_traj.score(
        'office', 'walk', write_estimate(tmp_path, noisy(gt_poses(SLUG))), curve=True
    )
    assert sorted(r['rte_curve']) == list(eval_traj.RTE_CURVE_M)
    assert r['rte_curve'][10] == r['rte10'] and r['rte_curve'][50] == r['rte50']
    assert r['rre_curve'][10] == r['rre10']
    longer = [L for L in eval_traj.RTE_CURVE_M if L >= r['length_m']]
    assert all(math.isnan(r['rte_curve'][L]) for L in longer)


def test_knots_and_gt_root(tmp_path):
    est = write_estimate(tmp_path, noisy(gt_poses(SLUG)))
    ref = eval_traj.score('office', 'walk', est)
    gt = tmp_path / 'gt'
    gt.mkdir()
    (gt / 'hidden__seq.tum').write_bytes(knots(SLUG).read_bytes())
    assert eval_traj.score('hidden', 'seq', est, knots=gt / 'hidden__seq.tum') == ref
    try:
        eval_traj.GT_ROOT = gt
        assert eval_traj.score('hidden', 'seq', est) == ref
    finally:
        eval_traj.GT_ROOT = None


def test_too_few_poses(tmp_path):
    r = eval_traj.score('office', 'walk', write_estimate(tmp_path, gt_poses(SLUG)[:5]))
    assert r['status'] == 'no_output'
