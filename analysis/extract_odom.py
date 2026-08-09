#!/usr/bin/env python3
"""Dump /odometry/filtered (the EKF localisation estimate) from the eval bags to CSV.

Companion to denoise_chassis_pose.py, which does the same for the ArUco ground
truth on /eval/chassis_pose. Same host-only constraint: no ROS, no mcap package,
so it reuses analysis/mcap_min.py's minimal MCAP reader and adds the one CDR
decoder it lacks (nav_msgs/Odometry).

Output: analysis/csv/<bag>_odom.csv
    t_header_s, t_rel_s, x, y, z, qx, qy, qz, qw, roll_deg, pitch_deg, yaw_deg
"""
import argparse
import csv
import math
import pathlib

from mcap_min import CDR, decode_header, read_messages

TOPIC = '/odometry/filtered'


def decode_odometry(data):
    """nav_msgs/Odometry: header, child_frame_id, pose(+cov), twist(+cov)."""
    c = CDR(data)
    t, frame = decode_header(c)
    child = c.string()
    px, py, pz = c.f64(3)
    qx, qy, qz, qw = c.f64(4)
    c.f64(36)                       # pose covariance, unused
    return dict(t=t, frame=frame, child=child, p=(px, py, pz), q=(qx, qy, qz, qw))


def quat_to_rpy(q):
    """XYZW quaternion -> (roll, pitch, yaw) in degrees, ZYX convention.

    Same convention as denoise_chassis_pose.quat_to_rpy so the two CSVs' angle
    columns are directly comparable.
    """
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return (0.0, 0.0, 0.0)
    x, y, z, w = x / n, y / n, z / n, w / n
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return tuple(math.degrees(v) for v in (roll, pitch, yaw))


def process(bag_dir, out_dir):
    bag_dir = pathlib.Path(bag_dir)
    mcaps = sorted(bag_dir.glob('*.mcap'))
    if not mcaps:
        raise RuntimeError(f'no .mcap in {bag_dir}')

    rows = []
    for _topic, _log_t, data in read_messages(str(mcaps[0]), topics={TOPIC}):
        m = decode_odometry(data)
        rows.append((m['t'], *m['p'], *m['q'], *quat_to_rpy(m['q'])))
    if not rows:
        raise RuntimeError(f'no {TOPIC} messages in {bag_dir}')
    rows.sort(key=lambda r: r[0])

    t0 = rows[0][0]
    out_dir = pathlib.Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / f'{bag_dir.name}_odom.csv'
    with open(path, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['t_header_s', 't_rel_s', 'x', 'y', 'z',
                    'qx', 'qy', 'qz', 'qw', 'roll_deg', 'pitch_deg', 'yaw_deg'])
        for r in rows:
            w.writerow([f'{r[0]:.9f}', f'{r[0] - t0:.9f}'] + [f'{v:.9f}' for v in r[1:]])
    return dict(bag=bag_dir.name, n=len(rows), duration_s=rows[-1][0] - t0, csv=str(path))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--bags', nargs='*', default=None)
    ap.add_argument('--out', default=str(pathlib.Path(__file__).resolve().parent / 'csv'))
    args = ap.parse_args()

    root = pathlib.Path(__file__).resolve().parents[1] / 'ros_ws' / 'bags'
    bags = [pathlib.Path(b) for b in args.bags] if args.bags else sorted(
        d for d in root.iterdir() if d.is_dir())

    for b in bags:
        try:
            rep = process(b, args.out)
            print(f"{rep['bag']}: {rep['n']} msgs, {rep['duration_s']:.1f} s -> {rep['csv']}")
        except RuntimeError as e:
            print(f'{b.name}: SKIP ({e})')


if __name__ == '__main__':
    main()
