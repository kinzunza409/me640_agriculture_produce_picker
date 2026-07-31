"""
WP5 (section 5): offline evaluation of the estimator against ground truth.

Core metrics (Umeyama-aligned ATE/RPE, time-offset search) operate on plain
numpy arrays of (timestamps, positions Nx3, orientations Nx4-quat [x,y,z,w])
so they are testable with no rosbag involved. `read_bag_trajectory()` is a
thin wrapper on top that extracts those arrays from a rosbag2 path for one
topic -- it imports rosbag2_py / rclpy lazily so plain `pytest` collection
of this module never requires a sourced ROS 2 environment.

Offline only (§5 WP5): re-run metrics against a recorded bag as many times
as needed; do not build a live comparator.
"""

import argparse
import pathlib

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy.optimize import minimize_scalar  # noqa: E402
from scipy.spatial.transform import Rotation, Slerp  # noqa: E402

# ---------------------------------------------------------------------------
# Umeyama alignment (Umeyama, 1991) -- closed-form rigid SE(3) least squares.
# ---------------------------------------------------------------------------


def umeyama_alignment(src, dst, with_scale=False):
    """
    Solve for the rigid transform mapping `src` onto `dst` in a least-squares sense.

    src, dst: (N,3) arrays of corresponding points, N>=3. Implements the
    closed-form solution of Umeyama, "Least-Squares Estimation of
    Transformation Parameters Between Two Point Patterns" (1991): SVD of
    the cross-covariance about the centroids, with a reflection guard on
    the last singular value so a valid rotation (not a reflection) is
    always returned.

    Returns (R, t, c): R is (3,3) rotation, t is (3,) translation, c is
    the scale factor (fixed at 1.0 unless with_scale=True). Apply via
    `apply_alignment(R, t, c, points)`.
    """
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    if src.shape != dst.shape or src.shape[0] < 3:
        raise ValueError(
            f'umeyama_alignment needs >=3 matched (N,3) points, got {src.shape}')

    n, m = src.shape
    mu_src = src.mean(axis=0)
    mu_dst = dst.mean(axis=0)
    src_c = src - mu_src
    dst_c = dst - mu_dst

    sigma_src = np.sum(src_c ** 2) / n
    cov = (dst_c.T @ src_c) / n

    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(m)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[-1, -1] = -1.0
    R = U @ S @ Vt

    if with_scale:
        c = float(np.trace(np.diag(D) @ S) / sigma_src)
    else:
        c = 1.0

    t = mu_dst - c * R @ mu_src
    return R, t, c


def apply_alignment(R, t, c, points):
    """Apply an (R, t, c) alignment, as returned by umeyama_alignment, to (N,3) points."""
    points = np.asarray(points, dtype=float)
    return c * (R @ points.T).T + t


# ---------------------------------------------------------------------------
# Time-synced interpolation.
# ---------------------------------------------------------------------------


def interpolate_positions(t, pos, query_t):
    """
    Linearly interpolate an (N,3) position array onto `query_t`.

    `t` must be sorted ascending. Callers are expected to first restrict
    `query_t` to the overlapping time range (see `_overlap_query_times`) --
    values outside `[t[0], t[-1]]` are silently clamped by `np.interp`.
    """
    t = np.asarray(t, dtype=float)
    pos = np.asarray(pos, dtype=float)
    out = np.empty((len(query_t), 3))
    for axis in range(3):
        out[:, axis] = np.interp(query_t, t, pos[:, axis])
    return out


def interpolate_orientations(t, quat, query_t):
    """
    Spherically interpolate an (N,4) xyzw quaternion array onto `query_t`.

    `t` must be sorted ascending and strictly increasing (a Slerp keyframe
    requirement). `query_t` must fall within `[t[0], t[-1]]`.
    """
    rotations = Rotation.from_quat(np.asarray(quat, dtype=float))
    slerp = Slerp(t, rotations)
    return slerp(query_t).as_quat()


def _overlap_query_times(shifted_truth_t, est_t):
    """Boolean mask selecting the `est_t` entries inside the shifted-truth time span."""
    t0 = max(shifted_truth_t[0], est_t[0])
    t1 = min(shifted_truth_t[-1], est_t[-1])
    return (est_t >= t0) & (est_t <= t1)


# ---------------------------------------------------------------------------
# ATE + time-offset search.
# ---------------------------------------------------------------------------


def ate_for_offset(dt, truth_t, truth_pos, est_t, est_pos):
    """
    Compute Umeyama-aligned ATE RMSE (metres) for a candidate truth-time shift `dt`.

    Shifts the truth timestamps by `dt`, interpolates the shifted truth
    position onto the overlapping subset of `est_t`, Umeyama-aligns
    `est_pos` onto that interpolated truth, and returns
    `(ate_rmse, mask, aligned_est, truth_interp)`. `ate_rmse` is `np.inf`
    when fewer than 3 samples overlap (unusable for either alignment or a
    meaningful RMSE).
    """
    shifted_truth_t = truth_t + dt
    mask = _overlap_query_times(shifted_truth_t, est_t)
    if mask.sum() < 3:
        return np.inf, mask, None, None

    query_t = est_t[mask]
    truth_interp = interpolate_positions(shifted_truth_t, truth_pos, query_t)
    R, t, c = umeyama_alignment(est_pos[mask], truth_interp)
    aligned_est = apply_alignment(R, t, c, est_pos[mask])
    errors = np.linalg.norm(aligned_est - truth_interp, axis=1)
    ate_rmse = float(np.sqrt(np.mean(errors ** 2)))
    return ate_rmse, mask, aligned_est, truth_interp


def estimate_time_offset(
        truth_t, truth_pos, est_t, est_pos,
        search_range_s=0.5, n_grid=201):
    """
    Search for the truth-time shift (seconds) that minimizes Umeyama-aligned ATE.

    Per §5 WP5, the camera<->robot time offset is a FREE PARAMETER and a
    first-class output, not a nuisance to discard -- callers are expected
    to report the returned value explicitly. Webcam timestamps commonly
    lag true exposure by tens of ms, so the default search half-range is
    +-500 ms.

    Does a coarse grid search over `+-search_range_s` (the ATE-vs-offset
    surface is not guaranteed convex because of interpolation effects),
    then refines with a bounded local optimizer around the best grid
    point.
    """
    truth_t = np.asarray(truth_t, dtype=float)
    est_t = np.asarray(est_t, dtype=float)
    grid = np.linspace(-search_range_s, search_range_s, n_grid)
    ates = np.array([
        ate_for_offset(dt, truth_t, truth_pos, est_t, est_pos)[0] for dt in grid])
    best_idx = int(np.argmin(ates))
    if not np.isfinite(ates[best_idx]):
        raise ValueError('no overlapping samples found for any candidate time offset')

    step = grid[1] - grid[0]
    lo = max(-search_range_s, grid[best_idx] - step)
    hi = min(search_range_s, grid[best_idx] + step)
    result = minimize_scalar(
        lambda dt: ate_for_offset(dt, truth_t, truth_pos, est_t, est_pos)[0],
        bounds=(lo, hi), method='bounded')
    return float(result.x)


# ---------------------------------------------------------------------------
# RPE.
# ---------------------------------------------------------------------------


def poses_from_pos_quat(pos, quat):
    """Build an (N,4,4) array of SE(3) matrices from (N,3) positions and (N,4) xyzw quats."""
    pos = np.asarray(pos, dtype=float)
    rot = Rotation.from_quat(np.asarray(quat, dtype=float)).as_matrix()
    poses = np.tile(np.eye(4), (len(pos), 1, 1))
    poses[:, :3, :3] = rot
    poses[:, :3, 3] = pos
    return poses


def relative_pose_error(truth_poses, est_poses, delta=1):
    """
    Compute RPE translation (m) and rotation (rad) errors at a fixed frame delta.

    `truth_poses` / `est_poses` are (N,4,4) SE(3) arrays that are already
    time-matched and, for `est_poses`, SE(3)-aligned into the truth frame
    (see `evaluate_trajectories`). Standard TUM-style RPE: the relative
    motion over `delta` frames is compared between the two trajectories,
    so it is insensitive to the global alignment and instead exposes
    local drift/noise.
    """
    n = len(truth_poses)
    if n <= delta:
        return np.array([]), np.array([])

    trans_errs = np.empty(n - delta)
    rot_errs = np.empty(n - delta)
    for i in range(n - delta):
        rel_truth = np.linalg.inv(truth_poses[i]) @ truth_poses[i + delta]
        rel_est = np.linalg.inv(est_poses[i]) @ est_poses[i + delta]
        err = np.linalg.inv(rel_truth) @ rel_est
        trans_errs[i] = np.linalg.norm(err[:3, 3])
        cos_angle = np.clip((np.trace(err[:3, :3]) - 1.0) / 2.0, -1.0, 1.0)
        rot_errs[i] = np.arccos(cos_angle)
    return trans_errs, rot_errs


def local_speed(t, pos):
    """
    Compute per-sample speed (m/s) from an (N,3) position array via finite differences.

    Uses `np.gradient` (central differences in the interior, one-sided at
    the endpoints) so the returned array has the same length as `t`/`pos`.
    """
    t = np.asarray(t, dtype=float)
    pos = np.asarray(pos, dtype=float)
    if len(t) < 2:
        return np.zeros(len(t))
    dt = np.gradient(t)
    dpos = np.gradient(pos, axis=0)
    return np.linalg.norm(dpos, axis=1) / np.clip(dt, 1e-9, None)


# ---------------------------------------------------------------------------
# Top-level pipeline.
# ---------------------------------------------------------------------------


def evaluate_trajectories(
        truth_t, truth_pos, truth_quat, est_t, est_pos, est_quat,
        search_range_s=0.5, n_grid=201, rpe_delta=1):
    """
    Run the full WP5 metrics pipeline on two plain-numpy trajectories.

    `truth_*`/`est_*` are (timestamps (N,) seconds, positions (N,3),
    orientations (N,4) xyzw quaternions) for the ground-truth and
    estimator trajectories respectively. Estimates the truth<->estimate
    time offset (§5 WP5) by minimizing Umeyama-aligned ATE, then reports
    ATE and RPE computed at that offset.

    Returns a dict with keys: `time_offset_s`, `ate_rmse_m`,
    `ate_errors_m` (per-sample), `matched_t`, `aligned_est_pos` (N,3, in
    the truth frame), `truth_pos_matched` (N,3), `rpe_trans_m`,
    `rpe_rot_rad`, `speed_mps` (per matched sample, from the truth
    trajectory), and `alignment` (the `(R, t, c)` tuple applied to the
    estimate).
    """
    truth_t = np.asarray(truth_t, dtype=float)
    truth_pos = np.asarray(truth_pos, dtype=float)
    truth_quat = np.asarray(truth_quat, dtype=float)
    est_t = np.asarray(est_t, dtype=float)
    est_pos = np.asarray(est_pos, dtype=float)
    est_quat = np.asarray(est_quat, dtype=float)

    time_offset_s = estimate_time_offset(
        truth_t, truth_pos, est_t, est_pos,
        search_range_s=search_range_s, n_grid=n_grid)

    shifted_truth_t = truth_t + time_offset_s
    mask = _overlap_query_times(shifted_truth_t, est_t)
    if mask.sum() < 3:
        raise ValueError('not enough overlapping samples at the estimated time offset')
    matched_t = est_t[mask]

    truth_pos_matched = interpolate_positions(shifted_truth_t, truth_pos, matched_t)
    truth_quat_matched = interpolate_orientations(shifted_truth_t, truth_quat, matched_t)
    est_pos_matched = est_pos[mask]
    est_quat_matched = est_quat[mask]

    R, t, c = umeyama_alignment(est_pos_matched, truth_pos_matched)
    aligned_est_pos = apply_alignment(R, t, c, est_pos_matched)

    ate_errors_m = np.linalg.norm(aligned_est_pos - truth_pos_matched, axis=1)
    ate_rmse_m = float(np.sqrt(np.mean(ate_errors_m ** 2)))

    aligned_est_rot = Rotation.from_matrix(
        R @ Rotation.from_quat(est_quat_matched).as_matrix())
    aligned_est_quat = aligned_est_rot.as_quat()

    truth_poses = poses_from_pos_quat(truth_pos_matched, truth_quat_matched)
    est_poses = poses_from_pos_quat(aligned_est_pos, aligned_est_quat)
    rpe_trans_m, rpe_rot_rad = relative_pose_error(truth_poses, est_poses, delta=rpe_delta)

    speed_mps = local_speed(matched_t, truth_pos_matched)

    return {
        'time_offset_s': time_offset_s,
        'ate_rmse_m': ate_rmse_m,
        'ate_errors_m': ate_errors_m,
        'matched_t': matched_t,
        'aligned_est_pos': aligned_est_pos,
        'truth_pos_matched': truth_pos_matched,
        'rpe_trans_m': rpe_trans_m,
        'rpe_rot_rad': rpe_rot_rad,
        'speed_mps': speed_mps,
        'alignment': (R, t, c),
    }


# ---------------------------------------------------------------------------
# Plots (§5 WP5): trajectory overlay, error vs time, error vs speed.
# ---------------------------------------------------------------------------


def plot_trajectory_overlay(result, out_path):
    """Save a top-down (X-Y) overlay of the aligned estimate against truth."""
    fig, ax = plt.subplots(figsize=(6, 6))
    truth = result['truth_pos_matched']
    est = result['aligned_est_pos']
    ax.plot(truth[:, 0], truth[:, 1], color='black', linewidth=1.5, label='truth')
    ax.plot(est[:, 0], est[:, 1], color='tab:orange', linewidth=1.0, label='estimate (aligned)')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_aspect('equal')
    ax.set_title(f'Trajectory overlay (offset={result["time_offset_s"] * 1000:.1f} ms)')
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_error_vs_time(result, out_path):
    """Save ATE (aligned position error) vs. time since the first matched sample."""
    fig, ax = plt.subplots(figsize=(8, 4))
    t0 = result['matched_t'][0]
    ax.plot(result['matched_t'] - t0, result['ate_errors_m'], color='tab:blue')
    ax.set_xlabel('time (s)')
    ax.set_ylabel('position error (m)')
    ax.set_title(f'ATE vs time (RMSE={result["ate_rmse_m"] * 1000:.1f} mm)')
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def plot_error_vs_speed(result, out_path):
    """
    Save ATE (aligned position error) vs. truth-trajectory speed.

    §9 item 9: rolling shutter causes a velocity-dependent pose bias that
    partly aliases with the time offset, so the offset fit absorbs part
    of it. This plot exposes what is left -- look for a residual trend
    with speed after time-offset correction.
    """
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.scatter(result['speed_mps'], result['ate_errors_m'], s=8, alpha=0.6, color='tab:red')
    ax.set_xlabel('truth speed (m/s)')
    ax.set_ylabel('position error (m)')
    ax.set_title('ATE vs speed (residual rolling-shutter check)')
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Rosbag reading wrapper -- lazy ROS import, module import must stay pytest-safe.
# ---------------------------------------------------------------------------


def _import_rosbag_deps():
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        raise ImportError(
            'reading a rosbag requires rosbag2_py/rclpy/rosidl_runtime_py, which are '
            'only importable inside a sourced ROS 2 environment') from exc
    return rosbag2_py, deserialize_message, get_message


def read_bag_trajectory(bag_path, topic):
    """
    Extract (timestamps, positions, orientations) arrays for one topic from a rosbag2 path.

    Supports any message with a `pose.pose` (geometry_msgs `Pose`)
    field -- that covers both `geometry_msgs/PoseWithCovarianceStamped`
    (WP3's `/eval/chassis_pose`) and `nav_msgs/Odometry`
    (`/odometry/filtered`) with identical extraction logic. Requires
    rosbag2_py/rclpy (a sourced ROS 2 environment); imported lazily so
    plain `pytest` collection of this module never needs ROS.

    Returns `(timestamps, positions, orientations)`: timestamps are (N,)
    float seconds, positions are (N,3), orientations are (N,4) xyzw
    quaternions, all sorted ascending in time.
    """
    rosbag2_py, deserialize_message, get_message = _import_rosbag_deps()

    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id='')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr', output_serialization_format='cdr')
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    type_by_topic = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in type_by_topic:
        raise KeyError(f'topic {topic!r} not found in bag {bag_path}')
    msg_type = get_message(type_by_topic[topic])
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))

    timestamps, positions, orientations = [], [], []
    while reader.has_next():
        _, data, t_ns = reader.read_next()
        msg = deserialize_message(data, msg_type)
        pose = msg.pose.pose
        timestamps.append(t_ns * 1e-9)
        positions.append([pose.position.x, pose.position.y, pose.position.z])
        orientations.append([
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w])

    order = np.argsort(timestamps)
    timestamps = np.asarray(timestamps, dtype=float)[order]
    positions = np.asarray(positions, dtype=float)[order]
    orientations = np.asarray(orientations, dtype=float)[order]
    return timestamps, positions, orientations


# ---------------------------------------------------------------------------
# CLI.
# ---------------------------------------------------------------------------


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        'bag', type=pathlib.Path,
        help='rosbag2 path (directory containing metadata.yaml)')
    parser.add_argument(
        '--truth-topic', default='/eval/chassis_pose',
        help='ground-truth pose topic, PoseWithCovarianceStamped (default: /eval/chassis_pose)')
    parser.add_argument(
        '--est-topic', default='/odometry/filtered',
        help='estimator odometry topic, nav_msgs/Odometry (default: /odometry/filtered)')
    parser.add_argument(
        '--out', type=pathlib.Path, default=None,
        help='output directory for plots (default: ./pose_eval_output)')
    parser.add_argument(
        '--search-range', type=float, default=0.5,
        help='time-offset search half-range, seconds (default: 0.5)')
    args = parser.parse_args(argv)

    out_dir = args.out or pathlib.Path('pose_eval_output')
    out_dir.mkdir(parents=True, exist_ok=True)

    truth_t, truth_pos, truth_quat = read_bag_trajectory(args.bag, args.truth_topic)
    est_t, est_pos, est_quat = read_bag_trajectory(args.bag, args.est_topic)

    result = evaluate_trajectories(
        truth_t, truth_pos, truth_quat, est_t, est_pos, est_quat,
        search_range_s=args.search_range)

    print(f'time offset: {result["time_offset_s"] * 1000:.2f} ms')
    print(f'ATE RMSE: {result["ate_rmse_m"] * 1000:.2f} mm')
    if len(result['rpe_trans_m']):
        rpe_trans_rmse = np.sqrt(np.mean(result['rpe_trans_m'] ** 2))
        rpe_rot_rmse = np.sqrt(np.mean(result['rpe_rot_rad'] ** 2))
        print(f'RPE translation RMSE: {rpe_trans_rmse * 1000:.2f} mm')
        print(f'RPE rotation RMSE: {np.degrees(rpe_rot_rmse):.3f} deg')

    plot_trajectory_overlay(result, out_dir / 'trajectory_overlay.png')
    plot_error_vs_time(result, out_dir / 'error_vs_time.png')
    plot_error_vs_speed(result, out_dir / 'error_vs_speed.png')
    print(f'Plots written to {out_dir}')


if __name__ == '__main__':
    main()
