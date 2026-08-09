#!/usr/bin/env python3
"""
Minimal de-noising of /eval/chassis_pose from the produce_picker_eval rosbags.

Reads the MCAP bags directly (no ROS / no mcap-library dependency -- see
`mcap_min.py` alongside this file) and writes, per bag, a raw CSV and a
de-noised CSV.

Design rationale, thresholds and measured effect: see
docs/chassis_pose_denoising.md. Short version of the pipeline:

  0. split into segments at recording gaps (dt > GAP_FACTOR x median dt)
  1. quaternion hemisphere continuity  (lossless bookkeeping)
  2. kinematic outlier gate vs a robust local reference -- medoid for
     rotation, component median for position (catches the ArUco
     planar-ambiguity branch flips)
  3. bilateral 3-sample moving median (residual single-frame despike)
  4. bilateral zero-phase Savitzky-Golay (window 9, poly 2) low-pass

Rejected samples are never in-filled with fabricated poses: they are written
with empty filtered fields and a `reject_reason`, so a consumer can drop or
interpolate them by its own policy.
"""
from __future__ import annotations

import argparse
import csv
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
from mcap_min import decode_pose_with_cov_stamped, read_messages  # noqa: E402

TOPIC = '/eval/chassis_pose'

# --- tuning constants (justified in docs/chassis_pose_denoising.md) ---------

# A dt this many times the median dt starts a new segment: filter windows are
# never allowed to straddle a recording gap.
GAP_FACTOR = 3.0

# Half-width of the centred window used to form the robust local reference
# (median). 10 -> a 21-sample window, ~0.67 s at the bags' 31.2 Hz. Wide
# enough that the correct PnP branch is a clear majority even in stretches
# where the solve is bouncing between branches every few frames.
REF_HALFWIDTH = 10

# Outlier gate. A sample is rejected if it deviates from the robust local
# reference by more than `clip(N_SIGMA * robust_sigma, MIN, MAX)`.
#
# MAX is a kinematic bound: deviation this large from a 0.67 s local median
# is not physically reachable by this chassis, so it caps the data-driven
# term rather than being overridden by it. That direction matters -- in
# segments where the ambiguity flips are frequent enough to dominate the MAD,
# `N_SIGMA * sigma` grows to metres and the gate stops gating at all (this
# is exactly what let 1.5 m / 153 deg blends through an earlier revision).
# MIN keeps the gate from collapsing onto the noise floor in very quiet
# stretches, where sigma is sub-millimetre and a 6-sigma gate would start
# rejecting ordinary jitter.
N_SIGMA = 6.0
POS_GATE_MIN_M = 0.010         # 10 mm
POS_GATE_MAX_M = 0.05          # 50 mm/frame  ~= 1.6 m/s
ROT_GATE_MIN_DEG = 3.0
ROT_GATE_MAX_DEG = 15.0        # 15 deg/frame ~= 470 deg/s

# Smoothing.
MEDIAN_WINDOW = 3              # samples, odd
SAVGOL_WINDOW = 9              # samples, odd  (~0.29 s -> ~3.5 Hz cutoff)
SAVGOL_POLY = 2


# --------------------------------------------------------------- quaternions

def quat_normalize(q):
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def enforce_hemisphere(q):
    """Flip sign so consecutive quaternions lie in the same hemisphere.

    q and -q are the same rotation; the sign the PnP solve happens to emit is
    arbitrary. Left unfixed it would look like a 360 deg jump to any
    component-wise operation below. Purely a bookkeeping step -- it changes
    no rotation.
    """
    q = q.copy()
    n_flips = 0
    for i in range(1, len(q)):
        if np.dot(q[i], q[i - 1]) < 0.0:
            q[i] = -q[i]
            n_flips += 1
    return q, n_flips


def quat_angle_between(q1, q2):
    """Geodesic angle (rad) between two unit quaternions, sign-agnostic."""
    d = np.abs(np.sum(q1 * q2, axis=-1)).clip(0.0, 1.0)
    return 2.0 * np.arccos(d)


def quat_medoid(q_win):
    """The window member minimising summed angular distance to the others.

    Used as the *gate reference* (outlier_gate), where the window is
    deliberately allowed to contain both ambiguity branches. A component-wise
    median is wrong here: on a window split evenly between two branches
    135.8 deg apart it returns a rotation 67.9 deg from BOTH of them -- a
    pose that was never observed, which then rejects the good samples and the
    flipped ones alike. A medoid is by construction an actually-observed
    rotation, so it lands on one branch (the majority branch whenever there
    is one) and the gate measures deviation from something real.
    """
    d = np.abs(q_win @ q_win.T).clip(0.0, 1.0)
    return q_win[np.argmin((2.0 * np.arccos(d)).sum(axis=1))]


def quat_mean_reference(q_win):
    """Cheap averaged rotation: component-wise median, renormalised.

    Used as a *smoothing output* (bilateral_median), never as a gate
    reference. Safe there precisely because the consistency mask has already
    guaranteed every member of q_win is within the rotation gate of the
    sample being smoothed, so the window is unimodal by construction and the
    degenerate bimodal case above cannot arise. A medoid would be wrong here
    for the opposite reason -- it just re-selects an existing sample and so
    does no smoothing at all.
    """
    ref = np.median(q_win, axis=0)
    n = np.linalg.norm(ref)
    if n < 1e-9:
        return q_win[len(q_win) // 2]
    return ref / n


def quat_to_rpy(q):
    qx, qy, qz, qw = q[..., 0], q[..., 1], q[..., 2], q[..., 3]
    sinr = 2 * (qw * qx + qy * qz)
    cosr = 1 - 2 * (qx ** 2 + qy ** 2)
    roll = np.arctan2(sinr, cosr)
    sinp = np.clip(2 * (qw * qy - qz * qx), -1.0, 1.0)
    pitch = np.arcsin(sinp)
    siny = 2 * (qw * qz + qx * qy)
    cosy = 1 - 2 * (qy ** 2 + qz ** 2)
    yaw = np.arctan2(siny, cosy)
    return np.stack([roll, pitch, yaw], axis=-1)


# ------------------------------------------------------------------ filters

def _robust_sigma(x):
    """Robust scale estimate: 1.4826 x MAD.

    Caveat on the name: the inputs here are deviation *magnitudes*
    (non-negative, so one-sided), not zero-mean residuals, and the 1.4826
    factor assumes a symmetric Gaussian. So `N_SIGMA * _robust_sigma(...)`
    is an order-of-magnitude robust scale, NOT a calibrated 6-sigma tail
    probability -- do not read the constant as a false-positive rate. It is
    used only as a soft data-driven term that the MIN/MAX clip bounds on
    both sides, and the rejection rate is empirically insensitive to it
    (see docs/chassis_pose_denoising.md §6).
    """
    med = np.median(x)
    return 1.4826 * np.median(np.abs(x - med))


def outlier_gate(p, q):
    """Flag samples that deviate non-physically from a robust local reference.

    Returns (keep_mask, reason_array, pos_gate_m, rot_gate_rad). The reference
    for sample i is built from a centred +/-REF_HALFWIDTH window *excluding i
    itself*, so a gross outlier cannot vote for its own acceptance: a
    component-wise median for position, and a medoid for rotation (see
    quat_medoid for why those differ).
    """
    n = len(p)
    keep = np.ones(n, dtype=bool)
    reason = np.array([''] * n, dtype=object)
    if n < 3:
        return keep, reason, POS_GATE_MAX_M, np.radians(ROT_GATE_MAX_DEG)

    pos_dev = np.zeros(n)
    rot_dev = np.zeros(n)
    for i in range(n):
        lo = max(0, i - REF_HALFWIDTH)
        hi = min(n, i + REF_HALFWIDTH + 1)
        sel = np.arange(lo, hi)
        sel = sel[sel != i]
        if len(sel) < 2:
            continue
        pos_dev[i] = np.linalg.norm(p[i] - np.median(p[sel], axis=0))
        rot_dev[i] = quat_angle_between(q[i], quat_medoid(q[sel]))

    pos_gate = float(np.clip(N_SIGMA * _robust_sigma(pos_dev),
                             POS_GATE_MIN_M, POS_GATE_MAX_M))
    rot_gate = float(np.clip(N_SIGMA * _robust_sigma(rot_dev),
                             np.radians(ROT_GATE_MIN_DEG), np.radians(ROT_GATE_MAX_DEG)))

    bad_pos = pos_dev > pos_gate
    bad_rot = rot_dev > rot_gate
    keep = ~(bad_pos | bad_rot)
    reason[bad_pos & bad_rot] = 'pos+rot_jump'
    reason[bad_pos & ~bad_rot] = 'pos_jump'
    reason[bad_rot & ~bad_pos] = 'rot_jump'
    return keep, reason, pos_gate, rot_gate


def _consistency_mask(p, q, i, lo, hi, pos_tol, rot_tol):
    """Neighbours in [lo,hi) that are locally consistent with sample i.

    This is what makes the smoothers below *bilateral*: a neighbour is only
    allowed to influence sample i if it is already within the outlier gate
    of sample i, in BOTH position and rotation. Without this, a smoothing
    window straddling a surviving ambiguity-branch discontinuity averages
    the two branches together and produces a pose that was never observed
    and is wrong by up to half the branch separation -- measured at 171 deg
    on the long bag before this was added. With it, the smoother is a strict
    no-op across such a discontinuity: worst case a sample is left exactly
    as measured, which is the correct failure mode for a minimal filter.

    Only the *contiguous* run of consistent neighbours containing i is
    returned. Allowing holes lets the degree-2 fit below span a gap and
    extrapolate into it, which produced 1.5 m / 150 deg excursions on the
    long bag; keeping the run contiguous means sample i is always interior
    to the fitted span, so the fit interpolates and can never run away.
    """
    sel = np.arange(lo, hi)
    ok = ((np.linalg.norm(p[sel] - p[i], axis=1) <= pos_tol) &
          (quat_angle_between(q[sel], q[i]) <= rot_tol))
    left = i
    while left - 1 >= lo and ok[left - 1 - lo]:
        left -= 1
    right = i
    while right + 1 < hi and ok[right + 1 - lo]:
        right += 1
    return np.arange(left, right + 1)


def bilateral_median(p, q, window, pos_tol, rot_tol):
    """Centred moving median over consistent neighbours only."""
    n = len(p)
    half = window // 2
    p_out, q_out = p.copy(), q.copy()
    if n < 3 or window < 3:
        return p_out, q_out
    for i in range(n):
        lo, hi = max(0, i - half), min(n, i + half + 1)
        sel = _consistency_mask(p, q, i, lo, hi, pos_tol, rot_tol)
        if len(sel) < 3:
            continue
        p_out[i] = np.median(p[sel], axis=0)
        q_out[i] = quat_mean_reference(q[sel])
    return p_out, q_out


def bilateral_savgol(p, q, window, poly, pos_tol, rot_tol):
    """Zero-phase Savitzky-Golay smoother over consistent neighbours only.

    Implemented directly (least-squares polynomial fit per window) so this
    script needs only numpy. Windows shrink at segment edges and around
    branch discontinuities rather than padding, so no data is invented at
    the boundaries. Evaluating the fitted polynomial at the sample's own
    time makes it zero-phase -- no lag is introduced, which matters because
    this is ground-truth data an estimator will be scored against.
    """
    n = len(p)
    half = window // 2
    p_out, q_out = p.copy(), q.copy()
    if n < poly + 2:
        return p_out, q_out
    for i in range(n):
        lo, hi = max(0, i - half), min(n, i + half + 1)
        sel = _consistency_mask(p, q, i, lo, hi, pos_tol, rot_tol)
        if len(sel) < poly + 2:
            continue
        tt = (sel - i).astype(float)
        V = np.vander(tt, poly + 1, increasing=True)
        cp, *_ = np.linalg.lstsq(V, p[sel], rcond=None)
        cq, *_ = np.linalg.lstsq(V, q[sel], rcond=None)
        p_out[i] = cp[0]          # fitted polynomial evaluated at t = 0
        q_out[i] = cq[0]
    return p_out, quat_normalize(q_out)


def filter_segment(p, q):
    """Run the full pipeline on one gap-free segment. Returns a dict."""
    q, n_hemi = enforce_hemisphere(quat_normalize(q))
    keep, reason, pos_gate, rot_gate = outlier_gate(p, q)

    pf = np.full_like(p, np.nan)
    qf = np.full_like(q, np.nan)
    if keep.sum() >= 3:
        pk, qk = p[keep].copy(), q[keep].copy()
        pk, qk = bilateral_median(pk, qk, MEDIAN_WINDOW, pos_gate, rot_gate)
        pk, qk = bilateral_savgol(pk, qk, SAVGOL_WINDOW, SAVGOL_POLY,
                                  pos_gate, rot_gate)
        pf[keep], qf[keep] = pk, qk
    elif keep.sum() > 0:
        pf[keep], qf[keep] = p[keep], q[keep]

    return dict(q_hemi=q, keep=keep, reason=reason, p_filt=pf, q_filt=qf,
                n_hemi=n_hemi, pos_gate=pos_gate, rot_gate=rot_gate)


# --------------------------------------------------------------------- I/O

def load_bag(path):
    rows = []
    for _topic, log_t, data in read_messages(path, topics={TOPIC}):
        m = decode_pose_with_cov_stamped(data)
        rows.append((m['t'], log_t * 1e-9, *m['p'], *m['q'],
                     *[m['cov'][i * 6 + i] for i in range(6)]))
    if not rows:
        raise RuntimeError(f'no {TOPIC} messages in {path}')
    return np.array(rows, dtype=float)


def segment_indices(t):
    dt = np.diff(t)
    med = np.median(dt)
    breaks = np.flatnonzero(dt > GAP_FACTOR * med) + 1
    bounds = np.concatenate([[0], breaks, [len(t)]])
    return [(bounds[i], bounds[i + 1]) for i in range(len(bounds) - 1)], med


def process(bag_dir, out_dir):
    bag_dir = pathlib.Path(bag_dir)
    mcaps = sorted(bag_dir.glob('*.mcap'))
    if not mcaps:
        raise RuntimeError(f'no .mcap in {bag_dir}')
    name = bag_dir.name

    a = load_bag(str(mcaps[0]))
    t_hdr, t_log = a[:, 0], a[:, 1]
    p, q, cov = a[:, 2:5], a[:, 5:9], a[:, 9:15]
    n = len(a)

    segs, med_dt = segment_indices(t_hdr)

    keep = np.zeros(n, dtype=bool)
    reason = np.array([''] * n, dtype=object)
    q_hemi = np.zeros_like(q)
    p_filt = np.full_like(p, np.nan)
    q_filt = np.full_like(q, np.nan)
    seg_id = np.zeros(n, dtype=int)
    n_hemi = 0
    gates = []

    for k, (lo, hi) in enumerate(segs):
        r = filter_segment(p[lo:hi], q[lo:hi])
        keep[lo:hi] = r['keep']
        reason[lo:hi] = r['reason']
        q_hemi[lo:hi] = r['q_hemi']
        p_filt[lo:hi] = r['p_filt']
        q_filt[lo:hi] = r['q_filt']
        seg_id[lo:hi] = k
        n_hemi += r['n_hemi']
        gates.append((r['pos_gate'], r['rot_gate']))

    rpy_raw = quat_to_rpy(q_hemi)
    rpy_filt = quat_to_rpy(q_filt)

    out_dir = pathlib.Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    raw_csv = out_dir / f'{name}_chassis_pose_raw.csv'
    with open(raw_csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_header_s', 't_rel_s', 't_log_s', 'x', 'y', 'z',
                    'qx', 'qy', 'qz', 'qw', 'roll_deg', 'pitch_deg', 'yaw_deg',
                    'cov_xx', 'cov_yy', 'cov_zz', 'cov_rxrx', 'cov_ryry', 'cov_rzrz',
                    'segment_id'])
        for i in range(n):
            w.writerow([f'{t_hdr[i]:.9f}', f'{t_hdr[i]-t_hdr[0]:.6f}', f'{t_log[i]:.9f}',
                        *[f'{v:.9f}' for v in p[i]], *[f'{v:.9f}' for v in q[i]],
                        *[f'{v:.6f}' for v in np.degrees(rpy_raw[i])],
                        *[f'{v:.9e}' for v in cov[i]], seg_id[i]])

    filt_csv = out_dir / f'{name}_chassis_pose_filtered.csv'
    with open(filt_csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_header_s', 't_rel_s', 'valid', 'reject_reason',
                    'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw',
                    'roll_deg', 'pitch_deg', 'yaw_deg',
                    'x_raw', 'y_raw', 'z_raw',
                    'qx_raw', 'qy_raw', 'qz_raw', 'qw_raw',
                    'cov_trace_pos', 'segment_id'])
        for i in range(n):
            if keep[i]:
                vals = ([f'{v:.9f}' for v in p_filt[i]] +
                        [f'{v:.9f}' for v in q_filt[i]] +
                        [f'{v:.6f}' for v in np.degrees(rpy_filt[i])])
            else:
                vals = [''] * 10
            w.writerow([f'{t_hdr[i]:.9f}', f'{t_hdr[i]-t_hdr[0]:.6f}',
                        int(keep[i]), reason[i], *vals,
                        *[f'{v:.9f}' for v in p[i]], *[f'{v:.9f}' for v in q_hemi[i]],
                        f'{cov[i][:3].sum():.9e}', seg_id[i]])

    # ------------------------------------------------------------- report
    d_raw = np.linalg.norm(np.diff(p, axis=0), axis=1)
    kk = keep & np.roll(keep, 1)
    kk[0] = False
    pf_ok = p_filt[keep]
    d_filt = np.linalg.norm(np.diff(pf_ok, axis=0), axis=1) if len(pf_ok) > 1 else np.array([0.0])
    ang_raw = np.degrees(quat_angle_between(q_hemi[1:], q_hemi[:-1]))
    qf_ok = q_filt[keep]
    ang_filt = (np.degrees(quat_angle_between(qf_ok[1:], qf_ok[:-1]))
                if len(qf_ok) > 1 else np.array([0.0]))
    shift = np.linalg.norm(p_filt[keep] - p[keep], axis=1)
    ashift = np.degrees(quat_angle_between(q_filt[keep], q_hemi[keep]))

    rep = {
        'bag': name, 'n': n, 'duration_s': t_hdr[-1] - t_hdr[0],
        'rate_hz': 1.0 / med_dt, 'n_segments': len(segs),
        'n_hemisphere_fixes': n_hemi,
        'n_rejected': int((~keep).sum()),
        'pct_rejected': 100.0 * (~keep).mean(),
        'reject_breakdown': {r: int((reason == r).sum())
                             for r in sorted(set(reason)) if r},
        'pos_gate_mm': [round(g[0] * 1e3, 2) for g in gates][:4],
        'rot_gate_deg': [round(np.degrees(g[1]), 2) for g in gates][:4],
        'step_mm_raw_p50_p95_max': [round(float(x) * 1e3, 3)
                                    for x in np.percentile(d_raw, [50, 95, 100])],
        'step_mm_filt_p50_p95_max': [round(float(x) * 1e3, 3)
                                     for x in np.percentile(d_filt, [50, 95, 100])],
        'step_deg_raw_p50_p95_max': [round(float(x), 3)
                                     for x in np.percentile(ang_raw, [50, 95, 100])],
        'step_deg_filt_p50_p95_max': [round(float(x), 3)
                                      for x in np.percentile(ang_filt, [50, 95, 100])],
        'shift_mm_p50_p95_max': [round(float(x) * 1e3, 3)
                                 for x in np.percentile(shift, [50, 95, 100])],
        'shift_deg_p50_p95_max': [round(float(x), 4)
                                  for x in np.percentile(ashift, [50, 95, 100])],
        'raw_csv': str(raw_csv), 'filtered_csv': str(filt_csv),
    }
    return rep


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--bags', nargs='*', default=None,
                    help='bag directories (default: ros_ws/bags/eval_bag_*)')
    ap.add_argument('--out', default=str(pathlib.Path(__file__).resolve().parent / 'csv'))
    args = ap.parse_args()

    if args.bags:
        bags = [pathlib.Path(b) for b in args.bags]
    else:
        root = pathlib.Path(__file__).resolve().parents[1] / 'ros_ws' / 'bags'
        bags = sorted(root.glob('eval_bag_*'))

    for b in bags:
        rep = process(b, args.out)
        print(f"\n=== {rep['bag']} ===")
        for k, v in rep.items():
            if k != 'bag':
                print(f'  {k}: {v}')


if __name__ == '__main__':
    main()
