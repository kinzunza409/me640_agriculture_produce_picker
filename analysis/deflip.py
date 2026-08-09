#!/usr/bin/env python3
"""Global two-state branch de-flip for the ArUco chassis pose.

`docs/chassis_pose_denoising.md` §7 leaves this open: the de-noiser rejects
frames where the planar-PnP ambiguity flips, but cannot repair a stretch that
sits on the wrong branch, because its window is local and both branches fit the
corners equally well. Across a long rejected run or a segment boundary the local
median settles on whichever branch is locally in the majority, so a run comes out
as blocks that are each internally consistent but mutually inconsistent.

This module resolves the branch globally instead, as that doc suggests.

Model
-----
The two planar-PnP solutions differ by a rotation of the target about an axis in
its own plane, i.e. a *body-frame* transform composed on the right:

    q_alt = q_obs . S

so the correction for a whole block composes on the right too, and undoing a
spurious jump J between two blocks is exactly c_next = J^-1 . c_prev. A run is
therefore fully described by one binary decision per block boundary: is this jump
real chassis motion, or a branch switch?

Because the observed jump itself supplies the candidate correction, no camera
intrinsics are needed — which matters, since `config/camera_info.yaml` does not
exist yet (docs/eval_handoff.md open item 5) and re-solving PnP is not possible.

Scoring uses only physical priors about the chassis, never the EKF: the estimator
being evaluated against this ground truth must not inform it.

  * attitude prior -- a chassis driving over a plank stays within a modest tilt of
    its own run-mean attitude; a branch flip moves it 50-170deg.
  * continuity prior -- rotating 135deg in 32 ms is not something this chassis does,
    so a large jump across a small dt is far more likely to be a flip than motion.

The majority-branch block (most samples) is taken as correct and corrections are
propagated outward from it in both directions, so the result is reported relative
to the branch the run actually spent most of its time on.

What this does NOT do
---------------------
Only *rotation* is repaired. The ambiguity displaces position as well, and the
alternate position solution cannot be recovered from the pose stream alone (it
needs the corner observations and intrinsics). Blocks that had to be corrected
therefore have their positions marked unusable rather than fixed, via the
returned `pos_ok` mask.
"""
import numpy as np

from quat_util import (hemisphere, mean_quat, quat_conj, quat_dist, quat_mul,
                       quat_norm)

JUMP_DEG = 25.0        # a step beyond this starts a new block
GAP_S = 0.35           # ...as does a recording gap, where the branch can change unseen
TILT_FREE_DEG = 12.0   # attitude this far from the run mean is free (real obstacle tilt)
TILT_SCALE_DEG = 8.0   # ...and is penalised quadratically beyond it
FLIP_PRIOR = 6.0       # cost of asserting a branch switch; keeps it from firing on noise
MAX_RATE_DPS = 120.0   # plausible chassis angular rate; a jump implying more is a flip
BEAM = 32              # beam width over cumulative corrections
MERGE_DEG = 3.0        # corrections closer than this are the same state


def _blocks(t, q):
    """Split the series where the branch could have changed."""
    step = quat_dist(q[:-1], q[1:])
    dt = np.diff(t)
    brk = np.flatnonzero((step > JUMP_DEG) | (dt > GAP_S)) + 1
    edges = np.concatenate([[0], brk, [len(q)]])
    return [(edges[i], edges[i + 1]) for i in range(len(edges) - 1)]


def _tilt_cost(q_block, c, q_ref):
    """Soft penalty for a block sitting far from the run's reference attitude."""
    d = quat_dist(quat_mul(q_block, np.broadcast_to(c, q_block.shape)), q_ref)
    excess = np.maximum(0.0, d - TILT_FREE_DEG) / TILT_SCALE_DEG
    return float(np.sum(excess * excess))


def _keep_cost(jump_deg, dt):
    """Penalty for calling a jump real motion, given how fast it would have to be."""
    plausible = max(MAX_RATE_DPS * max(dt, 1e-3), JUMP_DEG)
    excess = max(0.0, jump_deg - plausible) / TILT_SCALE_DEG
    return excess * excess


def _propagate(order, blocks, q, q_ref, jumps, dts, forward):
    """Beam search over the chain of keep/undo decisions, outward from the seed."""
    beam = [(0.0, np.array([0.0, 0.0, 0.0, 1.0]), {})]
    for a, b in zip(order[:-1], order[1:]):
        # The boundary between adjacent blocks a and b; going backwards the stored
        # jump is the one at the lower index, and must be inverted.
        bi = min(a, b)
        j = jumps[bi] if forward else quat_conj(jumps[bi])
        jd, dt = quat_dist(jumps[bi], np.array([0.0, 0.0, 0.0, 1.0]))[0], dts[bi]
        lo, hi = blocks[b]
        nxt = []
        for cost, c, path in beam:
            for undo in (False, True):
                c2 = quat_norm(quat_mul(quat_conj(j), c)) if undo else c
                add = (FLIP_PRIOR if undo else _keep_cost(jd, dt))
                nxt.append((cost + add + _tilt_cost(q[lo:hi], c2, q_ref),
                            c2, {**path, b: c2}))
        nxt.sort(key=lambda s: s[0])
        merged = []
        for s in nxt:
            if all(quat_dist(s[1], m[1])[0] > MERGE_DEG for m in merged):
                merged.append(s)
            if len(merged) >= BEAM:
                break
        beam = merged
    return beam[0][2] if beam else {}


def deflip(t, q, iters=2):
    """Resolve the ambiguity branch globally.

    Returns (q_fixed, pos_ok, info). `pos_ok` is False for samples whose block had
    to be corrected -- their rotation is now right but their position is not
    recoverable. `info` carries the block/correction bookkeeping for reporting.
    """
    q = hemisphere(quat_norm(np.asarray(q, dtype=float)))
    blocks = _blocks(t, q)
    if len(blocks) == 1:
        return q.copy(), np.ones(len(q), bool), dict(n_blocks=1, n_corrected=0,
                                                     pct_corrected=0.0, max_corr_deg=0.0)

    jumps, dts = {}, {}
    for i in range(len(blocks) - 1):
        e = blocks[i][1] - 1
        jumps[i] = quat_mul(quat_conj(q[e:e + 1]), q[e + 1:e + 2])[0]
        dts[i] = float(t[e + 1] - t[e])

    sizes = [hi - lo for lo, hi in blocks]
    seed = int(np.argmax(sizes))
    q_ref = mean_quat(q[blocks[seed][0]:blocks[seed][1]])

    corr = {}
    for _ in range(max(1, iters)):
        fwd = _propagate(list(range(seed, len(blocks))), blocks, q, q_ref, jumps, dts, True)
        bwd = _propagate(list(range(seed, -1, -1)), blocks, q, q_ref, jumps, dts, False)
        corr = {seed: np.array([0.0, 0.0, 0.0, 1.0]), **fwd, **bwd}
        # Re-centre the attitude prior on the corrected majority of the run.
        qc = np.concatenate([quat_mul(q[lo:hi], np.broadcast_to(corr[k], (hi - lo, 4)))
                             for k, (lo, hi) in enumerate(blocks)])
        q_ref = mean_quat(qc[np.argsort(quat_dist(qc, q_ref))[:max(10, len(qc) // 2)]])

    q_fixed = q.copy()
    pos_ok = np.ones(len(q), bool)
    n_corr, max_corr = 0, 0.0
    for k, (lo, hi) in enumerate(blocks):
        c = corr[k]
        ang = float(quat_dist(c, np.array([0.0, 0.0, 0.0, 1.0]))[0])
        q_fixed[lo:hi] = quat_mul(q[lo:hi], np.broadcast_to(c, (hi - lo, 4)))
        if ang > MERGE_DEG:
            pos_ok[lo:hi] = False
            n_corr += hi - lo
            max_corr = max(max_corr, ang)

    return hemisphere(q_fixed), pos_ok, dict(
        n_blocks=len(blocks), n_corrected=n_corr,
        pct_corrected=100.0 * n_corr / len(q), max_corr_deg=max_corr)
