"""
Sanity-check a recorded `eval.launch.py` bag before running `pose_eval.py` on it.

Checks the three pose topics that matter for analysis:
- `/eval/chassis_pose`, `/eval/ee_pose` -- ground truth (this package's own solve).
- `/odometry/filtered` -- the estimator under test's own chassis belief.

All three are REQUIRED: missing, too few messages, insufficient coverage of
the recording, NaN/Inf values, non-unit quaternions, or an implausible
consecutive-sample jump (implied linear/angular speed, not a flat per-message
diff) on any of them fails the bag. Every metric is printed with its actual
value next to the threshold it was compared against, whether it passed or
not -- not just a pass/fail verdict.

Everything else this package's `eval.launch.py` records by default
(`/imu/data`, `/tf`, `/tf_static`, `/eval/detections`) is reported for
visibility only and never fails the bag -- see docs/eval_handoff.md: whether
those actually land in the bag depends on the robot's own stack
(d435i_localization, the arm driver) running alongside `eval.launch.py`,
which this package doesn't launch or guarantee, so their absence is a
separate operational problem, not a ground-truth-recording defect this
checker is trying to catch.

Note: there is no dedicated "estimated EE pose" topic anywhere in this
workspace -- nothing under `ros_ws/src` publishes the Kinova arm's own belief
about its end-effector pose, so `/odometry/filtered` (chassis only) is the
only estimator-side topic this checker can require. If an estimated EE topic
is added later, wire it in as a fourth required topic.

Pose-array checks (`evaluate_pose_topic` and below) are plain numpy, no ROS
import, so this module stays importable under plain `pytest`. Bag reading is
lazy-imported (via `pose_eval.read_bag_trajectory` and `count_topic_messages`
below), same pattern as `pose_eval.py`.
"""

import argparse
import dataclasses
import pathlib

import numpy as np

DEFAULT_INFO_TOPICS = ['/imu/data', '/tf', '/tf_static', '/eval/detections']


# ---------------------------------------------------------------------------
# Pure numpy checks -- no ROS import, unit-testable without a sourced env.
# ---------------------------------------------------------------------------


def quat_angle_diff_rad(q1, q2):
    """
    Compute the angular distance (radians) between paired xyzw quaternions.

    `abs(dot)` handles the double-cover ambiguity (q and -q are the same
    rotation), so this is always in `[0, pi]` regardless of sign convention.
    """
    dot = np.abs(np.sum(np.asarray(q1) * np.asarray(q2), axis=-1))
    return 2.0 * np.arccos(np.clip(dot, -1.0, 1.0))


def compute_implied_speeds(t, pos, quat, min_dt_s=1e-3):
    """
    Compute per-consecutive-sample-pair implied linear (m/s) and angular (deg/s) speed.

    `delta t` is clipped at `min_dt_s` so a near-duplicate timestamp with a
    real position/orientation change reads as a (large) implied speed rather
    than a division blow-up. Returns `(linear_speed_mps, angular_speed_dps)`,
    each length `len(t) - 1` (empty arrays if `len(t) < 2`).
    """
    t = np.asarray(t, dtype=float)
    pos = np.asarray(pos, dtype=float)
    quat = np.asarray(quat, dtype=float)
    if len(t) < 2:
        return np.zeros(0), np.zeros(0)

    dt = np.diff(t)
    safe_dt = np.clip(dt, min_dt_s, None)
    linear_speed_mps = np.linalg.norm(np.diff(pos, axis=0), axis=1) / safe_dt
    angular_speed_dps = np.degrees(quat_angle_diff_rad(quat[:-1], quat[1:])) / safe_dt
    return linear_speed_mps, angular_speed_dps


def detect_pose_jumps(t, pos, quat, max_linear_speed_mps, max_angular_speed_dps, min_dt_s=1e-3):
    """
    Flag consecutive samples whose implied speed exceeds a physical-plausibility limit.

    This is a step-limit / implied-velocity check, not a flat per-message
    diff, so it doesn't false-positive on legitimately fast motion sampled at
    a normal rate -- only on a discontinuity that would require exceeding the
    given speed limit. Returns a list of dicts (index of the later sample in
    each flagged pair, its timestamp, the gap, and both implied speeds) --
    empty if no jump exceeds the limits.
    """
    t = np.asarray(t, dtype=float)
    if len(t) < 2:
        return []

    dt = np.diff(t)
    linear_speed_mps, angular_speed_dps = compute_implied_speeds(t, pos, quat, min_dt_s)

    jumps = []
    for i in range(len(dt)):
        if linear_speed_mps[i] > max_linear_speed_mps \
                or angular_speed_dps[i] > max_angular_speed_dps:
            jumps.append({
                'index': i + 1,
                't': float(t[i + 1]),
                'dt_s': float(dt[i]),
                'linear_speed_mps': float(linear_speed_mps[i]),
                'angular_speed_dps': float(angular_speed_dps[i]),
            })
    return jumps


def check_coverage(t, session_start, session_end, min_messages, coverage_tolerance_s):
    """
    Check whether a topic has enough messages spanning enough of the session.

    `session_start`/`session_end` are the earliest-first-sample /
    latest-last-sample across ALL required topics (see `_session_span`) --
    i.e. the recording span implied by the required topics collectively, not
    this topic alone. Returns `{'ok', 'reason', 'lead_gap_s', 'trail_gap_s'}`;
    the gap keys are `None` when there were no messages to compute them from.
    """
    n = len(t)
    if n == 0:
        return {'ok': False, 'reason': 'no messages', 'lead_gap_s': None, 'trail_gap_s': None}
    if n < min_messages:
        return {
            'ok': False, 'reason': f'only {n} message(s), need >= {min_messages}',
            'lead_gap_s': None, 'trail_gap_s': None,
        }

    lead_gap = t[0] - session_start
    trail_gap = session_end - t[-1]
    if lead_gap > coverage_tolerance_s:
        return {
            'ok': False,
            'reason': (
                f'starts {lead_gap:.2f}s after the session start '
                f'(> {coverage_tolerance_s}s tolerance)'),
            'lead_gap_s': lead_gap, 'trail_gap_s': trail_gap,
        }
    if trail_gap > coverage_tolerance_s:
        return {
            'ok': False,
            'reason': (
                f'ends {trail_gap:.2f}s before the session end '
                f'(> {coverage_tolerance_s}s tolerance)'),
            'lead_gap_s': lead_gap, 'trail_gap_s': trail_gap,
        }
    return {'ok': True, 'reason': 'ok', 'lead_gap_s': lead_gap, 'trail_gap_s': trail_gap}


def _metric(name, value, threshold, ok):
    return {'name': name, 'value': value, 'threshold': threshold, 'ok': bool(ok)}


@dataclasses.dataclass
class TopicReport:
    """Result of evaluating one required pose topic: one entry in `checks` per metric."""

    topic: str
    present: bool
    message_count: int = 0
    first_t: float = None
    last_t: float = None
    checks: list = dataclasses.field(default_factory=list)
    jumps: list = dataclasses.field(default_factory=list)
    ok: bool = False
    reason: str = None  # only set when present is False


def evaluate_pose_topic(
        topic, t, pos, quat, session_start, session_end, *,
        min_messages, coverage_tolerance_s,
        max_linear_speed_mps, max_angular_speed_dps, quat_norm_tol):
    """
    Run every check on one topic's (timestamps, positions, quaternions) arrays.

    Builds one `_metric()` entry per check (name, actual value, threshold,
    pass/fail) so the caller can print value-vs-threshold for every metric,
    not just the ones that failed. Finiteness gates jump detection -- diffing
    across a NaN produces meaningless jump numbers that would just add noise.
    """
    t = np.asarray(t, dtype=float)
    pos = np.asarray(pos, dtype=float)
    quat = np.asarray(quat, dtype=float)
    n = len(t)
    if n == 0:
        return TopicReport(
            topic=topic, present=False,
            reason='topic exists in the bag but published 0 messages')

    checks = [_metric('message_count', n, f'>= {min_messages}', n >= min_messages)]

    coverage = check_coverage(t, session_start, session_end, min_messages, coverage_tolerance_s)
    if coverage['lead_gap_s'] is not None:
        checks.append(_metric(
            'coverage_start_gap_s', round(coverage['lead_gap_s'], 3),
            f'<= {coverage_tolerance_s}', coverage['lead_gap_s'] <= coverage_tolerance_s))
        checks.append(_metric(
            'coverage_end_gap_s', round(coverage['trail_gap_s'], 3),
            f'<= {coverage_tolerance_s}', coverage['trail_gap_s'] <= coverage_tolerance_s))

    finite_mask = np.isfinite(pos).all(axis=1) & np.isfinite(quat).all(axis=1)
    all_finite = bool(finite_mask.all())
    bad_finite = int((~finite_mask).sum())
    checks.append(_metric('nan_or_inf_samples', bad_finite, '== 0', bad_finite == 0))

    quat_norm = np.linalg.norm(quat, axis=1)
    max_quat_dev = float(np.max(np.abs(quat_norm - 1.0)))
    checks.append(_metric(
        'max_quat_norm_deviation', round(max_quat_dev, 5), f'<= {quat_norm_tol}',
        max_quat_dev <= quat_norm_tol))

    bad_steps = int((np.diff(t) <= 0).sum()) if n > 1 else 0
    checks.append(_metric('non_monotonic_timestamp_steps', bad_steps, '== 0', bad_steps == 0))

    jumps = []
    if all_finite and n > 1:
        linear_speed_mps, angular_speed_dps = compute_implied_speeds(t, pos, quat)
        max_linear = float(linear_speed_mps.max())
        max_angular = float(angular_speed_dps.max())
        checks.append(_metric(
            'max_implied_linear_speed_mps', round(max_linear, 3),
            f'<= {max_linear_speed_mps}', max_linear <= max_linear_speed_mps))
        checks.append(_metric(
            'max_implied_angular_speed_dps', round(max_angular, 2),
            f'<= {max_angular_speed_dps}', max_angular <= max_angular_speed_dps))
        jumps = detect_pose_jumps(t, pos, quat, max_linear_speed_mps, max_angular_speed_dps)

    return TopicReport(
        topic=topic, present=True, message_count=n,
        first_t=float(t[0]), last_t=float(t[-1]),
        checks=checks, jumps=jumps, ok=all(c['ok'] for c in checks))


def compute_displacement_m(pos):
    """Euclidean distance of every sample from the first sample (initial position)."""
    pos = np.asarray(pos, dtype=float)
    if len(pos) == 0:
        return np.zeros(0)
    return np.linalg.norm(pos - pos[0], axis=1)


def compute_rotation_change_deg(quat):
    """Angular distance (deg) of every sample's orientation from the first sample's."""
    quat = np.asarray(quat, dtype=float)
    if len(quat) == 0:
        return np.zeros(0)
    return np.degrees(quat_angle_diff_rad(quat[0], quat))


def plot_pose_deltas(chassis, odom):
    """
    Build a two-subplot figure: displacement and rotation change from the initial pose, vs time.

    `chassis` and `odom` are each `(t, pos, quat)` tuples -- or `None` if
    that topic wasn't present in the bag -- for `/eval/chassis_pose` (the
    aruco-based ground truth) and `/odometry/filtered` (the localization
    estimate under test), respectively. Both series, when present, are
    plotted on each subplot so the two sources can be compared directly;
    time is zeroed to the earliest first sample across whichever of the
    two is present.
    """
    import matplotlib.pyplot as plt

    named = [
        ('aruco (chassis_pose)', chassis, 'tab:blue'),
        ('localization (odometry/filtered)', odom, 'tab:orange'),
    ]
    available = [
        (label, data, color) for label, data, color in named
        if data is not None and len(data[0])]
    if not available:
        raise ValueError('no pose data available to plot')

    t0 = min(data[0][0] for _, data, _ in available)

    fig, (ax_pos, ax_rot) = plt.subplots(2, 1, figsize=(8, 7), sharex=True)
    for label, (t, pos, quat), color in available:
        t = np.asarray(t, dtype=float)
        ax_pos.plot(t - t0, compute_displacement_m(pos), label=label, color=color)
        ax_rot.plot(t - t0, compute_rotation_change_deg(quat), label=label, color=color)

    ax_pos.set_ylabel('displacement from start (m)')
    ax_pos.set_title('Chassis displacement from initial position')
    ax_pos.legend()

    ax_rot.set_xlabel('time (s)')
    ax_rot.set_ylabel('rotation from start (deg)')
    ax_rot.set_title('Chassis rotation from initial orientation')
    ax_rot.legend()

    fig.tight_layout()
    return fig


def _ensure_interactive_backend():
    """
    Switch off of matplotlib's non-interactive 'Agg' backend so a figure can be shown on screen.

    `pose_eval` (imported lazily in `main()` below, for `read_bag_trajectory`)
    forces the headless 'Agg' backend at import time so its own CLI can save
    PNGs without a display. This plot is meant to be shown on screen instead,
    so undo that -- trying a few common interactive backends in order and
    leaving the current one in place if none of them are importable (e.g. no
    display available at all).
    """
    import matplotlib
    if matplotlib.get_backend().lower() != 'agg':
        return
    for backend in ('QtAgg', 'TkAgg', 'GTK3Agg'):
        try:
            matplotlib.use(backend, force=True)
            return
        except ImportError:
            continue


def _session_span(pose_arrays):
    """Compute min(first sample) / max(last sample) across all required topics that have data."""
    starts = [t[0] for t, _, _ in pose_arrays.values() if len(t)]
    ends = [t[-1] for t, _, _ in pose_arrays.values() if len(t)]
    if not starts:
        return None, None
    return min(starts), max(ends)


# ---------------------------------------------------------------------------
# Rosbag reading -- lazy import, same pattern as pose_eval.read_bag_trajectory.
# ---------------------------------------------------------------------------


def count_topic_messages(bag_path, topic):
    """
    Return the message count for `topic` in a rosbag2, or None if the topic isn't in the bag.

    Deliberately independent of message type (unlike `read_bag_trajectory`,
    which needs a `pose.pose` field) -- used for the informational topics
    (`/tf`, `/imu/data`, ...), whose message types don't have that shape.
    """
    try:
        import rosbag2_py
    except ImportError as exc:
        raise ImportError(
            'reading a rosbag requires rosbag2_py, which is only importable '
            'inside a sourced ROS 2 environment') from exc

    storage_options = rosbag2_py.StorageOptions(uri=str(bag_path), storage_id='')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr', output_serialization_format='cdr')
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    if topic not in {t.name for t in reader.get_all_topics_and_types()}:
        return None

    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    count = 0
    while reader.has_next():
        reader.read_next()
        count += 1
    return count


def _print_report(bag_path, required_reports, info_counts, session_start, session_end, usable):
    print(f'Bag: {bag_path}')
    if session_start is not None:
        print(
            f'Required-topic session span: {session_end - session_start:.1f}s '
            f'({session_start:.3f} -> {session_end:.3f})')
    else:
        print('Required-topic session span: N/A -- no required topic has any messages')

    print('\nRequired topics (every metric below must pass for the bag to be usable):')
    for r in required_reports:
        print(f'  [{"OK" if r.ok else "FAIL"}] {r.topic}')
        if not r.present:
            print(f'         {r.reason}')
            continue
        print(f'         {r.message_count} messages, {r.first_t:.3f} -> {r.last_t:.3f}')
        for c in r.checks:
            status = 'ok' if c['ok'] else 'FAIL'
            print(
                f'         - {c["name"]}: {c["value"]}  '
                f'(threshold: {c["threshold"]})  [{status}]')
        shown = r.jumps[:5]
        for jump in shown:
            print(
                f'           jump @ t={jump["t"]:.3f} (dt={jump["dt_s"] * 1000:.0f}ms): '
                f'{jump["linear_speed_mps"]:.2f} m/s, {jump["angular_speed_dps"]:.1f} deg/s')
        if len(r.jumps) > len(shown):
            print(f'           ... and {len(r.jumps) - len(shown)} more')

    print('\nInformational topics (reported only, never fail the bag):')
    for topic, count in info_counts.items():
        print(f'  [MISSING] {topic}' if count is None else f'  [present] {topic}: {count} msgs')

    print('\n' + ('USABLE' if usable else 'NOT USABLE'))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=pathlib.Path, help='rosbag2 path (dir with metadata.yaml)')
    parser.add_argument('--chassis-topic', default='/eval/chassis_pose')
    parser.add_argument('--ee-topic', default='/eval/ee_pose')
    parser.add_argument('--odom-topic', default='/odometry/filtered')
    parser.add_argument(
        '--info-topics', nargs='*', default=list(DEFAULT_INFO_TOPICS),
        help='reported for visibility only, never fail the bag (default: %(default)s)')
    parser.add_argument(
        '--min-messages', type=int, default=30,
        help='minimum message count for a required topic (default: 30)')
    parser.add_argument(
        '--coverage-tolerance-s', type=float, default=2.0,
        help=(
            'a required topic must start/end within this many seconds of the '
            'session span (default: 2.0)'))
    parser.add_argument(
        '--max-linear-speed-mps', type=float, default=5.0,
        help='implied linear speed above this between two samples is a jump (default: 5.0)')
    parser.add_argument(
        '--max-angular-speed-dps', type=float, default=720.0,
        help=(
            'implied angular speed above this between consecutive samples is a jump '
            '(default: 720.0)'))
    parser.add_argument(
        '--quat-norm-tol', type=float, default=1e-2,
        help='max allowed |norm(quaternion) - 1| (default: 0.01)')
    parser.add_argument(
        '--no-plot', action='store_true',
        help=(
            'skip the displacement/rotation-vs-time plot (it blocks on-screen until '
            'closed, so pass this for scripted/automated runs)'))
    args = parser.parse_args(argv)

    from produce_picker_eval.pose_eval import read_bag_trajectory

    required = {
        args.chassis_topic: 'chassis ground truth',
        args.ee_topic: 'EE ground truth',
        args.odom_topic: 'estimated chassis odometry',
    }

    pose_arrays = {}
    missing = []
    for topic in required:
        try:
            pose_arrays[topic] = read_bag_trajectory(args.bag, topic)
        except KeyError:
            missing.append(topic)

    session_start, session_end = _session_span(pose_arrays)

    reports = []
    for topic, label in required.items():
        if topic in missing:
            reports.append(TopicReport(
                topic=topic, present=False,
                reason=f'required topic missing from bag ({label})'))
            continue
        t, pos, quat = pose_arrays[topic]
        reports.append(evaluate_pose_topic(
            topic, t, pos, quat, session_start, session_end,
            min_messages=args.min_messages,
            coverage_tolerance_s=args.coverage_tolerance_s,
            max_linear_speed_mps=args.max_linear_speed_mps,
            max_angular_speed_dps=args.max_angular_speed_dps,
            quat_norm_tol=args.quat_norm_tol))

    info_counts = {topic: count_topic_messages(args.bag, topic) for topic in args.info_topics}

    usable = all(r.ok for r in reports)
    _print_report(args.bag, reports, info_counts, session_start, session_end, usable)

    if not args.no_plot:
        chassis_data = pose_arrays.get(args.chassis_topic)
        odom_data = pose_arrays.get(args.odom_topic)
        if chassis_data is not None or odom_data is not None:
            _ensure_interactive_backend()
            import matplotlib.pyplot as plt
            plot_pose_deltas(chassis_data, odom_data)
            print('\nDisplaying displacement/rotation-vs-time plot -- close the window to exit.')
            plt.show()

    return 0 if usable else 1


if __name__ == '__main__':
    raise SystemExit(main())
