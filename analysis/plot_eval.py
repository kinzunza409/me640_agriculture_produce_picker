#!/usr/bin/env python3
"""Localisation (EKF /odometry/filtered) vs ArUco ground truth (/eval/chassis_pose).

Inputs are the CSVs produced by:
  * denoise_chassis_pose.py -> <bag>_chassis_pose_filtered.csv   (ground truth)
  * extract_odom.py         -> <bag>_odom.csv                    (localisation)

Two figures:
  fig1  analysis/plots/error_by_experiment.png
        Per named experiment: RMS x-position error, roll error, pitch error.
  fig2  analysis/plots/localisation_vs_truth.png
        One run per obstacle material: x position and roll, EKF vs ArUco truth.

Frame handling
--------------
Ground truth is expressed in the camera frame; the EKF is in the odom frame, and
`world_t_camera` / `cube_t_base_link` are still identity placeholders (see
docs/eval_handoff.md open item 6), so the two are not in a common frame. Rather
than invent an extrinsic, both trajectories are converted to *motion relative to
their own initial pose, expressed in that initial body frame*:

    dp(t) = R(0)^T (p(t) - p(0))        dR(t) = R(0)^T R(t)

The unknown camera->odom rotation cancels exactly. What does not cancel is the
constant cube->base_link mount offset B: relative rotations are related by
dR_gt = B^T dR_ekf B, and the cube's lever arm off base_link leaks into dp
whenever the chassis rotates. With B an identity placeholder both are treated as
identity here, so a real mount offset shows up as (mostly rotation-correlated)
apparent error. Absolute accuracy numbers therefore want a calibrated B; the
comparison between surfaces, which is what these plots are for, does not.
"""
import argparse
import csv
import pathlib

import numpy as np

from deflip import deflip
from quat_util import (hemisphere, mean_quat, mat_to_quat, quat_conj, quat_mul,
                       quat_norm, quat_rot, quat_to_mat, quat_to_rpy, slerp_series)

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

CSV_DIR = pathlib.Path(__file__).resolve().parent / 'csv'
PLOT_DIR = pathlib.Path(__file__).resolve().parent / 'plots'

# Bars: dataviz categorical slots 1/2/3 (blue, orange, aqua). Lines reuse 1/2.
C_X, C_ROLL, C_PITCH = '#2a78d6', '#eb6834', '#1baf7a'
C_TRUTH, C_EKF = '#2a78d6', '#eb6834'
INK, INK_2, GRID = '#0b0b0b', '#52514e', '#dcdbd6'

# One bar group per *condition*; where a condition was run more than once the
# best run is shown (see pick_best -- chosen on ground-truth quality, never on
# which run happens to flatter the EKF).
CONDITIONS = [
    ('Flat ground', ['flat_ground_1', 'flat_ground_2', 'flat_ground_3', 'flat_ground_4']),
    ('Wood\npitch', ['pitch_wood_1']),
    ('Wood tall\npitch', ['pitch_wood_tall_1']),
    ('Wood tall\npitch + roll', ['pitch_roll_wood_tall_1', 'pitch_roll_wood_tall_2']),
    ('Soft foam\npitch', ['pitch_soft_foam_1']),
    ('Soft foam\npitch + roll', ['pitch_roll_soft_foam_1']),
]
EXPERIMENTS = [(b, b) for _, bags in CONDITIONS for b in bags]


def pick_best(results, bags):
    """Most trustworthy run of a condition: most ground-truth motion to align on,
    fewest samples lost to residual branch flips, least of the run repaired."""
    have = [b for b in bags if b in results]
    if not have:
        return None
    def quality(b):
        d = results[b]
        return (min(d['align_extent'], 1.0), -d['pct_flip'], -d['pct_corrected'])
    return max(have, key=quality)

# One representative run per obstacle material for the time-series figure.
MATERIALS = [
    ('pitch_wood_1', 'Wood — obstacle under both wheels (pitch)'),
    ('pitch_roll_wood_tall_2', 'Wood, tall — obstacle under one wheel (pitch + roll)'),
    ('pitch_roll_soft_foam_1', 'Soft foam — obstacle under one wheel (pitch + roll)'),
]

SETTLE_S = 0.5      # window used to form a robust initial reference pose
PLAUSIBLE_TILT_DEG = 40.0   # beyond this the chassis is not tilting, the solve flipped
MIN_ALIGN_EXTENT_M = 0.30   # below this the frame alignment is under-determined


# ------------------------------------------------------------------------- I/O

def load_truth(bag):
    """Ground truth: valid (non-rejected) filtered rows only."""
    t, p, q = [], [], []
    with open(CSV_DIR / f'{bag}_chassis_pose_filtered.csv') as fh:
        for r in csv.DictReader(fh):
            if r['valid'] not in ('1', 'True', 'true') or r['x'] == '':
                continue
            t.append(float(r['t_header_s']))
            p.append([float(r['x']), float(r['y']), float(r['z'])])
            q.append([float(r[k]) for k in ('qx', 'qy', 'qz', 'qw')])
    return np.array(t), np.array(p), np.array(q)


def load_odom(bag):
    t, p, q = [], [], []
    with open(CSV_DIR / f'{bag}_odom.csv') as fh:
        for r in csv.DictReader(fh):
            t.append(float(r['t_header_s']))
            p.append([float(r['x']), float(r['y']), float(r['z'])])
            q.append([float(r[k]) for k in ('qx', 'qy', 'qz', 'qw')])
    return np.array(t), np.array(p), np.array(q)


def relative_motion(t, p, q):
    """Motion relative to the initial pose, in the initial body frame."""
    ref = t <= t[0] + SETTLE_S
    q0 = mean_quat(q[ref])
    p0 = np.median(p[ref], axis=0)
    q0c = np.broadcast_to(quat_conj(q0), q.shape)
    dp = quat_rot(q0c, p - p0)
    drpy = quat_to_rpy(quat_mul(q0c, hemisphere(quat_norm(q))))
    return dp, drpy


def kabsch(a, b):
    """Rotation R minimising ||b - a R^T||, i.e. mapping a-frame vectors into b."""
    u, _, vt = np.linalg.svd(a.T @ b)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    return vt.T @ np.diag([1.0, 1.0, d]) @ u.T


def relative_motion_q(t, p, q):
    """As relative_motion(), but returns the relative rotation as a quaternion."""
    ref = t <= t[0] + SETTLE_S
    q0c = np.broadcast_to(quat_conj(mean_quat(q[ref])), q.shape)
    return None, quat_mul(q0c, hemisphere(quat_norm(q)))


def rot_conjugate_quat(R, q):
    """B dR B^T for each dR, done as matrices then converted back to quaternions."""
    out = np.empty_like(q)
    for i, qi in enumerate(q):
        out[i] = mat_to_quat(R @ quat_to_mat(qi) @ R.T)
    return out




def compare(bag):
    """Resample the EKF onto ground-truth timestamps and difference them.

    The cube->base_link mount rotation is an uncalibrated identity placeholder, so
    ground-truth motion does not arrive on the same axes as the EKF's (it lands on
    the camera's optical axes). It is recovered per run with a Kabsch fit of the
    two relative-displacement clouds and applied to the ground truth, which puts
    both on the robot's own axes — so "x" below really is robot-forward.

    That fit needs the run to actually contain motion; `align_cond` reports the
    ground-truth displacement extent it was fitted on, and callers must treat a
    small value as "not aligned" rather than "aligned well".
    """
    tg, pg, qg = load_truth(bag)
    to, po, qo = load_odom(bag)

    lo, hi = max(tg[0], to[0]), min(tg[-1], to[-1])
    m = (tg >= lo) & (tg <= hi)
    tg, pg, qg = tg[m], pg[m], qg[m]
    if len(tg) < 20:
        raise RuntimeError(f'{bag}: only {len(tg)} overlapping ground-truth samples')

    qg, pos_ok, flip_info = deflip(tg, qg)

    po_i = np.stack([np.interp(tg, to, po[:, i]) for i in range(3)], axis=-1)
    qo_i = slerp_series(to, qo, tg)

    dp_g, drpy_g = relative_motion(tg, pg, qg)
    dp_o, drpy_o = relative_motion(tg, po_i, qo_i)
    _, q_rel_g = relative_motion_q(tg, pg, qg)

    B = kabsch(dp_g, dp_o)
    dp_g = dp_g @ B.T
    q_rel_g = rot_conjugate_quat(B, q_rel_g)
    drpy_g = quat_to_rpy(q_rel_g)
    _, q_rel_o = relative_motion_q(tg, po_i, qo_i)
    align_extent = float(np.linalg.norm(dp_g.max(axis=0) - dp_g.min(axis=0)))

    # Residual ArUco branch flips survive the de-noiser (chassis_pose_denoising.md
    # §7): the chassis cannot physically roll or pitch past PLAUSIBLE_TILT_DEG
    # driving over a plank, so anything beyond it is a flip, not a measurement.
    ok = (np.abs(drpy_g[:, 0]) < PLAUSIBLE_TILT_DEG) & (np.abs(drpy_g[:, 1]) < PLAUSIBLE_TILT_DEG)

    return dict(bag=bag, t=tg - tg[0], dp_truth=dp_g, rpy_truth=drpy_g,
                dp_ekf=dp_o, rpy_ekf=drpy_o, ok=ok,
                q_truth_rel=q_rel_g, q_ekf_rel=q_rel_o,
                err_x=dp_o[:, 0] - dp_g[:, 0], pos_ok=pos_ok,
                flip_info=flip_info,
                err_roll=(drpy_o[:, 0] - drpy_g[:, 0])[ok],
                err_pitch=(drpy_o[:, 1] - drpy_g[:, 1])[ok],
                pct_flip=100.0 * (1.0 - ok.mean()),
                pct_corrected=flip_info['pct_corrected'], align_extent=align_extent,
                n=len(tg))


def rms(v):
    return float(np.sqrt(np.mean(np.square(v))))


# ------------------------------------------------------------------------ plots

def style(ax):
    ax.set_facecolor('none')
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK_2, labelsize=9, length=3)
    ax.grid(True, axis='y', color=GRID, lw=0.7, alpha=0.9)
    ax.set_axisbelow(True)


def fig_error_bars(results, out):
    pairs = [(lbl, pick_best(results, bags)) for lbl, bags in CONDITIONS]
    pairs = [(lbl, b) for lbl, b in pairs if b]
    labels, keys = [lbl for lbl, _ in pairs], [b for _, b in pairs]
    series = [
        ('X position error (cm)', C_X, [rms(results[b]['err_x']) * 100 for b in keys]),
        ('Roll error (°)', C_ROLL, [rms(results[b]['err_roll']) for b in keys]),
        ('Pitch error (°)', C_PITCH, [rms(results[b]['err_pitch']) for b in keys]),
    ]

    x = np.arange(len(keys))
    w = 0.26
    fig, ax = plt.subplots(figsize=(11, 5.0))
    fig.patch.set_facecolor('#fcfcfb')

    for i, (name, color, vals) in enumerate(series):
        off = (i - 1) * w
        ax.bar(x + off, vals, w * 0.92, label=name, color=color, zorder=3)
        for xi, v in zip(x + off, vals):
            ax.annotate(f'{v:.1f}', (xi, v), textcoords='offset points',
                        xytext=(0, 3), ha='center', fontsize=7.5, color=INK_2)

    style(ax)
    ax.set_xticks(x)
    ax.set_xticklabels(labels, fontsize=8.5, color=INK_2)
    ax.set_ylabel('RMS error', fontsize=10, color=INK_2)
    ax.set_title('RMS Error of EKF Localization', fontsize=14, color=INK, pad=14)
    ax.legend(frameon=False, fontsize=9, ncol=3, loc='upper left',
              bbox_to_anchor=(0, -0.18), labelcolor=INK_2)
    fig.text(0.5, 0.012,
             'Best run shown per condition. Ground truth de-flipped globally before '
             'comparison; residual flips excluded from the angle bars.',
             fontsize=8, color=INK_2, va='bottom', ha='center')
    fig.tight_layout(rect=(0, 0.075, 1, 1))
    fig.savefig(out, dpi=170, facecolor=fig.get_facecolor())
    plt.close(fig)


def fig_timeseries(results, out):
    rows = [(bag, title) for bag, title in MATERIALS if bag in results]
    fig, axes = plt.subplots(len(rows), 2, figsize=(11, 8.4), sharex='row')
    fig.patch.set_facecolor('#fcfcfb')

    for r, (bag, title) in enumerate(rows):
        d = results[bag]
        panels = [
            (axes[r][0], 'X position (m)', d['dp_truth'][:, 0], d['dp_ekf'][:, 0]),
            (axes[r][1], 'Roll (°)',
             np.where(d['ok'], d['rpy_truth'][:, 0], np.nan), d['rpy_ekf'][:, 0]),
        ]
        for ax, ylab, truth, ekf in panels:
            ax.plot(d['t'], truth, lw=2.0, color=C_TRUTH, label='ArUco ground truth')
            ax.plot(d['t'], ekf, lw=2.0, color=C_EKF, label='EKF localisation')
            style(ax)
            ax.set_ylabel(ylab, fontsize=9.5, color=INK_2)
            if r == len(rows) - 1:
                ax.set_xlabel('time (s)', fontsize=9.5, color=INK_2)

        axes[r][0].set_title(title, fontsize=10.5, color=INK, loc='left', pad=8)
        axes[r][1].set_title(f'{d["pct_flip"]:.0f}% of truth samples dropped as ArUco flips',
                             fontsize=8.5, color='#e34948', loc='right', pad=8)

    axes[0][0].legend(frameon=False, fontsize=9, loc='upper left', labelcolor=INK_2)
    fig.suptitle('Localisation vs ground truth over each obstacle material',
                 fontsize=13, color=INK, x=0.008, ha='left', y=0.995)
    fig.text(0.008, 0.012,
             'Both trajectories are referenced to their own start pose; ground truth is '
             'rotated onto the robot axes by a per-run fit. Gaps in the blue roll trace are '
             'samples rejected as residual ArUco branch flips.',
             fontsize=7.5, color=INK_2, va='bottom')
    fig.tight_layout(rect=(0, 0.035, 1, 0.97))
    fig.savefig(out, dpi=170, facecolor=fig.get_facecolor())
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out', default=str(PLOT_DIR))
    args = ap.parse_args()
    out = pathlib.Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    results = {}
    for bag, _ in EXPERIMENTS:
        try:
            results[bag] = compare(bag)
        except (FileNotFoundError, RuntimeError, IndexError) as e:
            print(f'  skip {bag}: {e}')

    print(f'{"bag":26s} {"n":>6s} {"gt_move_m":>9s} {"flip%":>6s} '
          f'{"x_rms_cm":>9s} {"roll_rms":>9s} {"pitch_rms":>10s}')
    for bag, _ in EXPERIMENTS:
        if bag not in results:
            continue
        d = results[bag]
        flag = '' if d['align_extent'] >= MIN_ALIGN_EXTENT_M else '   <- too little GT motion to align'
        print(f'{bag:26s} {d["n"]:6d} {d["align_extent"]:9.2f} {d["pct_flip"]:6.1f} '
              f'{rms(d["err_x"]) * 100:9.2f} {rms(d["err_roll"]):9.2f} '
              f'{rms(d["err_pitch"]):10.2f}{flag}')

    fig_error_bars(results, out / 'error_by_experiment.png')
    fig_timeseries(results, out / 'localisation_vs_truth.png')
    print(f'\nwrote {out}/error_by_experiment.png')
    print(f'wrote {out}/localisation_vs_truth.png')


if __name__ == '__main__':
    main()
