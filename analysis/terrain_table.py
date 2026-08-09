#!/usr/bin/env python3
"""Terrain-class comparison table: flat ground vs soft foam vs wood.

Pools per-sample errors across every run of a terrain class rather than averaging
each run's summary, so a long run counts for more than a short one and a class
with one thin run cannot look artificially clean.

Columns are split into three groups deliberately:
  * what the terrain DID to the robot (tilt actually experienced) -- the stimulus,
  * how badly the EKF tracked it -- the result,
  * how well the ArUco ground truth held up -- the confidence you can place in
    the middle group.

Run after denoise_chassis_pose.py and extract_odom.py. See plot_eval.py for the
frame handling and deflip.py for the branch repair.
"""
import csv

import numpy as np

import plot_eval as P
from quat_util import quat_dist

TERRAINS = [
    ('Flat ground', ['flat_ground_1', 'flat_ground_2', 'flat_ground_3', 'flat_ground_4']),
    ('Soft foam', ['pitch_soft_foam_1', 'pitch_roll_soft_foam_1']),
    ('Wood', ['pitch_wood_1', 'pitch_wood_tall_1',
              'pitch_roll_wood_tall_1', 'pitch_roll_wood_tall_2']),
]


def valid_fraction(bag):
    """Share of published chassis-pose messages the de-noiser kept."""
    n = k = 0
    with open(P.CSV_DIR / f'{bag}_chassis_pose_filtered.csv') as fh:
        for r in csv.DictReader(fh):
            n += 1
            k += r['valid'] in ('1', 'True', 'true')
    return k, n


MAX_RESIDUAL_FLIP_PCT = 20.0   # above this a run's ground truth is still branch-broken


def collect(bags, max_flip=None):
    acc = dict(roll_err=[], pitch_err=[], yaw_err=[], x_err=[],
               roll_gt=[], pitch_gt=[], dur=0.0, kept=0, total=0,
               corrected=[], runs=0)
    for b in bags:
        d = P.compare(b)
        if max_flip is not None and d['pct_flip'] > max_flip:
            continue
        ok = d['ok']
        acc['roll_err'].append(d['err_roll'])
        acc['pitch_err'].append(d['err_pitch'])
        acc['yaw_err'].append((d['rpy_ekf'][:, 2] - d['rpy_truth'][:, 2])[ok])
        acc['x_err'].append(d['err_x'])
        acc['roll_gt'].append(d['rpy_truth'][ok, 0])
        acc['pitch_gt'].append(d['rpy_truth'][ok, 1])
        acc['dur'] += float(d['t'][-1])
        k, n = valid_fraction(b)
        acc['kept'] += k
        acc['total'] += n
        acc['corrected'].append(d['pct_corrected'])
        acc['runs'] += 1
    return {k: (np.concatenate(v) if isinstance(v, list) and v and
                isinstance(v[0], np.ndarray) else v) for k, v in acc.items()}


def main(max_flip=None):
    rows = []
    for name, bags in TERRAINS:
        a = collect(bags, max_flip)
        if not a['runs']:
            continue
        rows.append((name, dict(
            runs=a['runs'], dur=a['dur'],
            tilt_roll=np.percentile(np.abs(a['roll_gt']), 95),
            tilt_pitch=np.percentile(np.abs(a['pitch_gt']), 95),
            roll_rms=P.rms(a['roll_err']), roll_p95=np.percentile(np.abs(a['roll_err']), 95),
            pitch_rms=P.rms(a['pitch_err']), pitch_p95=np.percentile(np.abs(a['pitch_err']), 95),
            yaw_rms=P.rms(a['yaw_err']),
            x_rms=P.rms(a['x_err']) * 100,
            kept=100.0 * a['kept'] / a['total'],
            corrected=float(np.mean(a['corrected'])))))

    hdr = ['terrain', 'runs', 'dur_s', 'tilt_roll', 'tilt_pitch', 'roll_rms', 'roll_p95',
           'pitch_rms', 'pitch_p95', 'yaw_rms', 'x_rms_cm', 'gt_kept%', 'gt_fixed%']
    print(' | '.join(f'{h:>10s}' for h in hdr))
    for name, r in rows:
        print(' | '.join([f'{name:>10s}', f'{r["runs"]:>10d}', f'{r["dur"]:>10.0f}'] +
                         [f'{r[k]:>10.1f}' for k in
                          ('tilt_roll', 'tilt_pitch', 'roll_rms', 'roll_p95', 'pitch_rms',
                           'pitch_p95', 'yaw_rms', 'x_rms', 'kept', 'corrected')]))


def combined(max_flip=None):
    """Total attitude error (geodesic angle, roll/pitch/yaw combined) and total
    position error (3-D norm, xyz combined), as RMS and standard deviation.

    The geodesic angle is the single rotation taking the EKF attitude onto the
    ground-truth attitude, so it combines the three axes without the double
    counting that summing per-axis Euler errors would cause.
    """
    print(f'{"terrain":10s} {"n":>7s} | {"ang_rms":>8s} {"ang_std":>8s} | '
          f'{"lin_rms":>8s} {"lin_std":>8s}   (deg, cm)')
    for name, bags in TERRAINS:
        ang, lin = [], []
        for b in bags:
            d = P.compare(b)
            if max_flip is not None and d['pct_flip'] > max_flip:
                continue
            ang.append(quat_dist(d['q_truth_rel'], d['q_ekf_rel'])[d['ok']])
            lin.append(np.linalg.norm(d['dp_ekf'] - d['dp_truth'], axis=1) * 100.0)
        if not ang:
            continue
        a, l = np.concatenate(ang), np.concatenate(lin)
        print(f'{name:10s} {len(a):7d} | {P.rms(a):8.2f} {a.std():8.2f} | '
              f'{P.rms(l):8.2f} {l.std():8.2f}')


if __name__ == '__main__':
    print('ALL RUNS')
    main()
    print(f'\nRUNS WITH <{MAX_RESIDUAL_FLIP_PCT:.0f}% RESIDUAL FLIPS ONLY')
    main(MAX_RESIDUAL_FLIP_PCT)
    print('\nCOMBINED — ALL RUNS')
    combined()
    print(f'\nCOMBINED — <{MAX_RESIDUAL_FLIP_PCT:.0f}% RESIDUAL FLIPS ONLY')
    combined(MAX_RESIDUAL_FLIP_PCT)
