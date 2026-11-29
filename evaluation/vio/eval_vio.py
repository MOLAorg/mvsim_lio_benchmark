#!/usr/bin/env python3
"""APE of a VIO estimate against the IMU ground truth of a rawlog-to-euroc export.

Usage: eval_vio.py GT.csv EST [--openvins] [--tum-out EST.tum]

GT.csv is mav0/state_groundtruth_estimate0/data.csv of the export (pose of
imu0, EuRoC format). EST is a TUM file of the IMU pose, or with --openvins the
state file of OpenVINS (save_total_state: time, JPL q_GtoI, which has the
components of the Hamilton q_ItoG, then p_IinG). The ground truth is
interpolated at the estimate stamps. Prints:

  ape, ape_rot     position [m] and rotation [deg] RMSE after an SE(3) Umeyama fit
  ape4, ape4_rot   the same after a fit of yaw and translation only (4 DoF)
  len_m            ground-truth path length over the estimated interval
"""
import argparse
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from eval_traj import inv, rot_angle_deg, to_T, umeyama  # noqa: E402
from vertical_tilt import yaw_fit  # noqa: E402


def load_est(path, openvins):
    d = np.loadtxt(path, comments='#', ndmin=2)
    if openvins:
        d = np.column_stack([d[:, 0], d[:, 5:8], d[:, 1:5]])
    d = d[np.argsort(d[:, 0])]
    _, idx = np.unique(d[:, 0], return_index=True)
    return d[idx, :8]


def load_gt(path):
    d = np.loadtxt(path, delimiter=',', comments='#', ndmin=2)
    t = d[:, 0] * 1e-9
    q = d[:, [5, 6, 7, 4]]  # wxyz to xyzw
    return t, d[:, 1:4], Rotation.from_quat(q)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('gt')
    ap.add_argument('est')
    ap.add_argument('--openvins', action='store_true')
    ap.add_argument('--tum-out')
    a = ap.parse_args()

    est = load_est(a.est, a.openvins)
    if a.tum_out:
        np.savetxt(a.tum_out, est, fmt=['%.9f'] + ['%.9f'] * 7)
    tg, pg, rg = load_gt(a.gt)
    te = est[:, 0]
    keep = (te >= tg[0]) & (te <= tg[-1])
    te = te[keep]
    E = to_T(est[keep, 1:4], est[keep, 4:8])
    pgi = np.column_stack([np.interp(te, tg, pg[:, i]) for i in range(3)])
    G = to_T(pgi, Slerp(tg, rg)(te).as_quat())

    res = {}
    for name, T in (('', umeyama(E[:, :3, 3], G[:, :3, 3])),
                    ('4', yaw_fit(E[:, :3, 3], G[:, :3, 3]))):
        A = T @ E
        err = np.linalg.norm(A[:, :3, 3] - G[:, :3, 3], axis=1)
        rot = rot_angle_deg(np.einsum('nij,njk->nik', inv(G)[:, :3, :3], A[:, :3, :3]))
        res[f'ape{name}'] = np.sqrt(np.mean(err**2))
        res[f'ape{name}_rot'] = np.sqrt(np.mean(rot**2))
        res[f'ape{name}_max'] = err.max()
        res[f'ape{name}_max_t'] = te[np.argmax(err)] - tg[0]
    seg = np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1)
    print(f'poses {len(te)} from t0+{te[0] - tg[0]:.2f} s to t0+{te[-1] - tg[0]:.2f} s, '
          f'len_m {seg.sum():.2f}')
    for k, v in res.items():
        print(f'{k} {v:.4f}')


if __name__ == '__main__':
    main()
