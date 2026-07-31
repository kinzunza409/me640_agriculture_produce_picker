"""§6.2 test 7: WP5 metrics recover an injected time offset and pose error."""

import numpy as np
from produce_picker_eval.pose_eval import estimate_time_offset, evaluate_trajectories
import pytest
from scipy.spatial.transform import Rotation

# Deliberately injected, known ground truth for the test to recover.
KNOWN_TIME_OFFSET_S = 0.083  # ~2.5 frames at 30 Hz -- §5 WP5's own example magnitude
KNOWN_BIAS_M = np.array([0.02, -0.01, 0.006])
NOISE_SIGMA_M = 0.003
SAMPLE_PERIOD_S = 1.0 / 30.0


def _figure_eight_trajectory(n_samples=180, hz=30.0, scale=1.2, height=0.3, omega=0.6):
    """
    Build a deterministic figure-eight truth trajectory with tangent orientation.

    Deliberately NOT a plain circle: a circular arc is rotationally
    symmetric about the circle's center, so a pure SE(3) rotation can map
    one time-shifted arc onto another and the ATE-vs-offset objective
    becomes nearly flat -- degenerate for recovering a unique time
    offset. A figure-eight (lemniscate-like) path has no such symmetry.
    """
    t = np.arange(n_samples) / hz
    theta = omega * t
    x = scale * np.sin(theta)
    y = scale * np.sin(theta) * np.cos(theta)
    pos = np.stack([x, y, np.full_like(theta, height)], axis=1)

    dx_dtheta = scale * np.cos(theta)
    dy_dtheta = scale * np.cos(2.0 * theta)
    yaw = np.arctan2(dy_dtheta, dx_dtheta)  # tangent to the path
    quat = Rotation.from_euler('z', yaw).as_quat()
    return t, pos, quat


def _synthetic_pair(rng):
    """
    Build a (truth, estimate) pair with a known time shift, bias, and noise.

    The estimate is the same underlying motion, sampled at the same
    physical instants as truth, but (a) its clock reads KNOWN_TIME_OFFSET_S
    ahead of truth's, and (b) its reported position carries a constant
    translation bias plus small iid Gaussian noise -- a global rigid bias
    is exactly what Umeyama alignment should absorb, so ATE should reflect
    only the noise term, not the bias (see test_pose_error_recovered).
    """
    truth_t, truth_pos, truth_quat = _figure_eight_trajectory()
    est_t = truth_t + KNOWN_TIME_OFFSET_S
    est_pos = truth_pos + KNOWN_BIAS_M + rng.normal(0, NOISE_SIGMA_M, truth_pos.shape)
    est_quat = truth_quat.copy()
    return truth_t, truth_pos, truth_quat, est_t, est_pos, est_quat


def test_time_offset_recovered():
    """
    §6.2 test 7 (offset half).

    The known KNOWN_TIME_OFFSET_S clock shift applied to the estimate's
    timestamps is recovered by estimate_time_offset() to within 2 sample
    periods.
    """
    rng = np.random.default_rng(0)
    truth_t, truth_pos, _, est_t, est_pos, _ = _synthetic_pair(rng)

    recovered = estimate_time_offset(truth_t, truth_pos, est_t, est_pos)

    assert abs(recovered - KNOWN_TIME_OFFSET_S) < 2 * SAMPLE_PERIOD_S


def test_pose_error_recovered():
    """
    §6.2 test 7 (pose-error half).

    evaluate_trajectories() must recover both injected errors, in the
    place each belongs: the constant translation bias shows up in the
    fitted Umeyama alignment (a global rigid offset is exactly what
    alignment is for), while the residual ATE after alignment reflects
    only the injected per-sample Gaussian noise.
    """
    rng = np.random.default_rng(0)
    truth_t, truth_pos, truth_quat, est_t, est_pos, est_quat = _synthetic_pair(rng)

    result = evaluate_trajectories(
        truth_t, truth_pos, truth_quat, est_t, est_pos, est_quat)

    assert abs(result['time_offset_s'] - KNOWN_TIME_OFFSET_S) < 2 * SAMPLE_PERIOD_S

    R, t, c = result['alignment']
    assert c == 1.0
    assert np.allclose(R, np.eye(3), atol=1e-2), 'no rotation was injected'
    assert np.allclose(t, -KNOWN_BIAS_M, atol=5e-3), \
        'alignment translation should recover the injected constant bias'

    expected_ate = np.sqrt(3) * NOISE_SIGMA_M  # RMS of iid N(0, sigma^2) in 3 axes
    assert result['ate_rmse_m'] == pytest.approx(expected_ate, rel=0.6)


def test_rpe_and_speed_shapes():
    """RPE and speed arrays come back with sane shapes/signs alongside ATE."""
    rng = np.random.default_rng(1)
    truth_t, truth_pos, truth_quat, est_t, est_pos, est_quat = _synthetic_pair(rng)

    result = evaluate_trajectories(
        truth_t, truth_pos, truth_quat, est_t, est_pos, est_quat)

    assert len(result['rpe_trans_m']) == len(result['matched_t']) - 1
    assert np.all(result['rpe_trans_m'] >= 0.0)
    assert np.all(result['rpe_rot_rad'] >= 0.0)
    assert len(result['speed_mps']) == len(result['matched_t'])
    assert np.all(result['speed_mps'] > 0.0)  # never stationary along the figure-eight


def test_offset_search_returns_zero_for_unshifted_identical_trajectories():
    """Sanity check: with no injected offset or error, the recovered offset is ~0."""
    truth_t, truth_pos, _ = _figure_eight_trajectory()

    recovered = estimate_time_offset(truth_t, truth_pos, truth_t, truth_pos)

    assert abs(recovered) < SAMPLE_PERIOD_S
