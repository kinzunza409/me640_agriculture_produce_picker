"""Pure-numpy tests for bag_health_check.py -- no rosbag/ROS import needed."""

import numpy as np
from produce_picker_eval.bag_health_check import (
    check_coverage,
    compute_displacement_m,
    compute_rotation_change_deg,
    detect_pose_jumps,
    evaluate_pose_topic,
    quat_angle_diff_rad,
)
import pytest

IDENTITY_QUAT = [0.0, 0.0, 0.0, 1.0]


def _straight_line_trajectory(n=60, hz=30.0, speed_mps=0.5):
    """Build a clean, steady trajectory: constant velocity, fixed orientation, no NaNs/jumps."""
    t = np.arange(n) / hz
    pos = np.stack([speed_mps * t, np.zeros(n), np.zeros(n)], axis=1)
    quat = np.tile(IDENTITY_QUAT, (n, 1))
    return t, pos, quat


def test_quat_angle_diff_right_angle():
    q1 = np.array(IDENTITY_QUAT)
    q2 = np.array([0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)])  # 90 deg about z
    angle = quat_angle_diff_rad(q1, q2)
    assert angle == pytest.approx(np.pi / 2, abs=1e-6)


def test_quat_angle_diff_handles_double_cover():
    q1 = np.array(IDENTITY_QUAT)
    q2 = -np.array(IDENTITY_QUAT)  # same rotation, opposite sign
    assert quat_angle_diff_rad(q1, q2) == pytest.approx(0.0, abs=1e-9)


def test_detect_pose_jumps_flags_teleport():
    t, pos, quat = _straight_line_trajectory()
    pos[30] += np.array([5.0, 0.0, 0.0])  # a 5 m teleport in one 1/30s frame -> ~150 m/s
    jumps = detect_pose_jumps(t, pos, quat, max_linear_speed_mps=5.0, max_angular_speed_dps=720.0)
    flagged_indices = {j['index'] for j in jumps}
    assert 30 in flagged_indices
    assert 31 in flagged_indices  # the jump also shows up on the way back down


def test_detect_pose_jumps_clean_trajectory_has_none():
    t, pos, quat = _straight_line_trajectory(speed_mps=0.5)
    jumps = detect_pose_jumps(t, pos, quat, max_linear_speed_mps=5.0, max_angular_speed_dps=720.0)
    assert jumps == []


def test_check_coverage_ok():
    t = np.linspace(0.0, 10.0, 50)
    result = check_coverage(
        t, session_start=0.0, session_end=10.0, min_messages=30, coverage_tolerance_s=2.0)
    assert result['ok']


def test_check_coverage_too_few_messages():
    t = np.linspace(0.0, 10.0, 5)
    result = check_coverage(
        t, session_start=0.0, session_end=10.0, min_messages=30, coverage_tolerance_s=2.0)
    assert not result['ok']
    assert 'message' in result['reason']


def test_check_coverage_starts_late():
    t = np.linspace(5.0, 10.0, 50)  # doesn't cover the first 5s of the session
    result = check_coverage(
        t, session_start=0.0, session_end=10.0, min_messages=30, coverage_tolerance_s=2.0)
    assert not result['ok']
    assert 'starts' in result['reason']


def test_check_coverage_ends_early():
    t = np.linspace(0.0, 5.0, 50)  # doesn't cover the last 5s of the session
    result = check_coverage(
        t, session_start=0.0, session_end=10.0, min_messages=30, coverage_tolerance_s=2.0)
    assert not result['ok']
    assert 'ends' in result['reason']


EVAL_KWARGS = {
    'min_messages': 30, 'coverage_tolerance_s': 2.0,
    'max_linear_speed_mps': 5.0, 'max_angular_speed_dps': 720.0, 'quat_norm_tol': 1e-2,
}


def _checks_by_name(report):
    return {c['name']: c for c in report.checks}


def test_evaluate_pose_topic_clean_passes():
    t, pos, quat = _straight_line_trajectory()
    report = evaluate_pose_topic(
        '/eval/chassis_pose', t, pos, quat, session_start=t[0], session_end=t[-1], **EVAL_KWARGS)
    assert report.ok
    assert all(c['ok'] for c in report.checks)


def test_evaluate_pose_topic_flags_nan():
    t, pos, quat = _straight_line_trajectory()
    pos[10, 0] = np.nan
    report = evaluate_pose_topic(
        '/eval/ee_pose', t, pos, quat, session_start=t[0], session_end=t[-1], **EVAL_KWARGS)
    assert not report.ok
    assert not _checks_by_name(report)['nan_or_inf_samples']['ok']


def test_evaluate_pose_topic_flags_non_unit_quaternion():
    t, pos, quat = _straight_line_trajectory()
    quat[15] = [0.0, 0.0, 0.0, 2.0]  # norm 2, not unit
    report = evaluate_pose_topic(
        '/eval/ee_pose', t, pos, quat, session_start=t[0], session_end=t[-1], **EVAL_KWARGS)
    assert not report.ok
    assert not _checks_by_name(report)['max_quat_norm_deviation']['ok']


def test_evaluate_pose_topic_flags_non_monotonic_timestamps():
    t, pos, quat = _straight_line_trajectory()
    t[20] = t[19]  # duplicate timestamp
    report = evaluate_pose_topic(
        '/odometry/filtered', t, pos, quat, session_start=t[0], session_end=t[-1], **EVAL_KWARGS)
    assert not report.ok
    assert not _checks_by_name(report)['non_monotonic_timestamp_steps']['ok']


def test_evaluate_pose_topic_flags_jump():
    t, pos, quat = _straight_line_trajectory()
    pos[30] += np.array([5.0, 0.0, 0.0])
    report = evaluate_pose_topic(
        '/eval/chassis_pose', t, pos, quat, session_start=t[0], session_end=t[-1], **EVAL_KWARGS)
    assert not report.ok
    assert len(report.jumps) > 0
    assert not _checks_by_name(report)['max_implied_linear_speed_mps']['ok']


def test_compute_displacement_m_from_straight_line():
    _, pos, _ = _straight_line_trajectory(n=10, hz=1.0, speed_mps=1.0)
    disp = compute_displacement_m(pos)
    assert disp[0] == pytest.approx(0.0)
    np.testing.assert_allclose(disp, pos[:, 0])  # motion is purely along x, from the origin


def test_compute_displacement_m_empty():
    assert compute_displacement_m(np.zeros((0, 3))).shape == (0,)


def test_compute_rotation_change_deg_quarter_turns():
    quat = np.array([
        [0.0, 0.0, 0.0, 1.0],                                # identity
        [0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)],    # 90 deg about z
        [0.0, 0.0, 1.0, 0.0],                                # 180 deg about z
    ])
    rot = compute_rotation_change_deg(quat)
    np.testing.assert_allclose(rot, [0.0, 90.0, 180.0], atol=1e-4)


def test_compute_rotation_change_deg_empty():
    assert compute_rotation_change_deg(np.zeros((0, 4))).shape == (0,)


def test_evaluate_pose_topic_empty_is_not_present():
    report = evaluate_pose_topic(
        '/eval/ee_pose', [], np.zeros((0, 3)), np.zeros((0, 4)),
        session_start=0.0, session_end=10.0, **EVAL_KWARGS)
    assert not report.present
    assert not report.ok
    assert report.reason is not None
