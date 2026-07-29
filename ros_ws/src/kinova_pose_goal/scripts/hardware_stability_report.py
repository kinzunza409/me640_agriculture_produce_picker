#!/usr/bin/env python3
"""Summarize a Husky3/Kinova local-stability rosbag against test gates."""

import argparse
import json
import math
import statistics
import sys
from pathlib import Path

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message


def frame(name):
    return name.strip().lstrip('/')


def vector3(value):
    return (float(value.x), float(value.y), float(value.z))


def quaternion(value):
    return normalize((float(value.x), float(value.y), float(value.z), float(value.w)))


def normalize(q):
    norm = math.sqrt(sum(value * value for value in q))
    if norm < 1.0e-12:
        raise ValueError('zero-length quaternion')
    return tuple(value / norm for value in q)


def conjugate(q):
    return (-q[0], -q[1], -q[2], q[3])


def multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return normalize((
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ))


def rotate(q, v):
    x, y, z = v
    qv = (x, y, z, 0.0)
    # Do not normalize qv: quaternion multiplication for vectors must preserve
    # magnitude, so expand the two products directly.
    qx, qy, qz, qw = q
    tx = 2.0 * (qy * z - qz * y)
    ty = 2.0 * (qz * x - qx * z)
    tz = 2.0 * (qx * y - qy * x)
    return (
        x + qw * tx + (qy * tz - qz * ty),
        y + qw * ty + (qz * tx - qx * tz),
        z + qw * tz + (qx * ty - qy * tx),
    )


def compose(first, second):
    """Compose parent->middle and middle->child transforms."""
    first_t, first_q = first
    second_t, second_q = second
    rotated = rotate(first_q, second_t)
    return (
        tuple(first_t[index] + rotated[index] for index in range(3)),
        multiply(first_q, second_q),
    )


def rpy(q):
    x, y, z, w = q
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return roll, pitch, math.atan2(siny_cosp, cosy_cosp)


def angular_distance(a, b):
    dot = abs(sum(x * y for x, y in zip(normalize(a), normalize(b))))
    return 2.0 * math.acos(max(0.0, min(1.0, dot)))


def world_tilt_delta(reference, current):
    """Return roll/pitch change in world axes while intentionally ignoring yaw."""
    world_delta = multiply(current, conjugate(reference))
    roll, pitch, _ = rpy(world_delta)
    return roll, pitch, math.hypot(roll, pitch)


def rms(values):
    return math.sqrt(statistics.fmean(value * value for value in values)) if values else None


class TransformTree:
    def __init__(self):
        self.edges = {}

    def update(self, transform):
        parent = frame(transform.header.frame_id)
        child = frame(transform.child_frame_id)
        if not parent or not child or parent == child:
            return
        self.edges[child] = (
            parent,
            (vector3(transform.transform.translation), quaternion(transform.transform.rotation)),
        )

    def lookup(self, parent, child):
        parent = frame(parent)
        child = frame(child)
        if parent == child:
            return ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        chain = []
        current = child
        visited = set()
        while current != parent:
            if current in visited or current not in self.edges:
                return None
            visited.add(current)
            next_parent, transform = self.edges[current]
            chain.append(transform)
            current = next_parent
        result = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        for transform in reversed(chain):
            result = compose(result, transform)
        return result


def parse_arguments():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', help='rosbag2 directory')
    parser.add_argument('--storage-id', default='mcap')
    parser.add_argument('--expected-travel', type=float, default=1.0)
    parser.add_argument('--travel-tolerance', type=float, default=0.2)
    parser.add_argument('--output', help='write the JSON report to this path')
    return parser.parse_args()


def main():
    args = parse_arguments()
    bag_path = Path(args.bag)
    if not bag_path.exists():
        raise FileNotFoundError(bag_path)

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=args.storage_id),
        rosbag2_py.ConverterOptions('', ''),
    )
    topic_types = {
        item.name: item.type for item in reader.get_all_topics_and_types()
    }
    message_types = {name: get_message(type_name) for name, type_name in topic_types.items()}

    tree = TransformTree()
    latest_world_base = None
    reference_world_base = None
    reference_world_ee = None
    last_command_time = None
    target_count = 0
    command_times = []
    status_codes = []
    odom_positions = []
    chassis_tilt = []
    chassis_roll = []
    chassis_pitch = []
    ee_tilt = []
    ee_roll = []
    ee_pitch = []
    tracking_position_errors = []
    tracking_orientation_errors = []

    while reader.has_next():
        topic, serialized, timestamp = reader.read_next()
        message = deserialize_message(serialized, message_types[topic])

        if topic in ('/tf', '/tf_static'):
            for transform in message.transforms:
                tree.update(transform)
            message_time = timestamp / 1.0e9
            tracking_active = (
                last_command_time is not None and
                message_time - last_command_time <= 0.2
            )
            if latest_world_base is not None and tracking_active:
                base_to_ee = tree.lookup('base_link', 'end_effector_link')
                if base_to_ee is not None:
                    world_to_ee = multiply(latest_world_base, base_to_ee[1])
                    if reference_world_ee is None:
                        reference_world_ee = world_to_ee
                    roll, pitch, tilt = world_tilt_delta(reference_world_ee, world_to_ee)
                    ee_roll.append(roll)
                    ee_pitch.append(pitch)
                    ee_tilt.append(tilt)
            continue

        if topic == '/imu/data':
            world_to_sensor = quaternion(message.orientation)
            base_to_sensor = tree.lookup('base_link', message.header.frame_id)
            if base_to_sensor is not None:
                latest_world_base = multiply(world_to_sensor, conjugate(base_to_sensor[1]))
                message_time = timestamp / 1.0e9
                tracking_active = (
                    last_command_time is not None and
                    message_time - last_command_time <= 0.2
                )
                if reference_world_base is not None and tracking_active:
                    roll, pitch, tilt = world_tilt_delta(
                        reference_world_base, latest_world_base
                    )
                    chassis_roll.append(roll)
                    chassis_pitch.append(pitch)
                    chassis_tilt.append(tilt)
            continue

        if topic == '/kinova/target_pose':
            target_count += 1
            continue

        if topic == '/servo_node/status':
            status_codes.append(int(message.code))
            continue

        if topic == '/husky3/platform/odom':
            message_time = timestamp / 1.0e9
            if last_command_time is not None and message_time - last_command_time <= 0.2:
                odom_positions.append(vector3(message.pose.pose.position))
            continue

        if topic == '/servo_node/pose_target_cmds':
            command_time = timestamp / 1.0e9
            command_times.append(command_time)
            last_command_time = command_time
            if reference_world_base is None and latest_world_base is not None:
                reference_world_base = latest_world_base
            base_to_ee = tree.lookup('base_link', 'end_effector_link')
            if base_to_ee is not None:
                desired_position = vector3(message.pose.position)
                desired_orientation = quaternion(message.pose.orientation)
                actual_position, actual_orientation = base_to_ee
                if reference_world_ee is None and latest_world_base is not None:
                    reference_world_ee = multiply(latest_world_base, actual_orientation)
                tracking_position_errors.append(math.sqrt(sum(
                    (desired_position[index] - actual_position[index]) ** 2
                    for index in range(3)
                )))
                tracking_orientation_errors.append(
                    angular_distance(desired_orientation, actual_orientation)
                )

    travel = None
    if len(odom_positions) >= 2:
        start = odom_positions[0]
        end = odom_positions[-1]
        travel = math.hypot(end[0] - start[0], end[1] - start[1])

    command_rate = None
    max_command_gap = None
    if len(command_times) >= 2:
        gaps = [b - a for a, b in zip(command_times, command_times[1:])]
        duration = command_times[-1] - command_times[0]
        command_rate = (len(command_times) - 1) / duration if duration > 0.0 else None
        max_command_gap = max(gaps)

    chassis_rms = rms(chassis_tilt)
    ee_rms = rms(ee_tilt)
    tilt_ratio = ee_rms / chassis_rms if chassis_rms and ee_rms is not None else None
    position_rms = rms(tracking_position_errors)
    orientation_rms = rms(tracking_orientation_errors)

    gates = {
        'travel': travel is not None and
                  abs(travel - args.expected_travel) <= args.travel_tolerance,
        'one_latched_target': target_count == 1,
        'command_rate': command_rate is not None and 40.0 <= command_rate <= 60.0,
        'command_gap': max_command_gap is not None and max_command_gap < 0.2,
        'servo_status': bool(status_codes) and set(status_codes) == {0},
        'position_tracking': position_rms is not None and position_rms <= 0.020,
        'orientation_tracking': orientation_rms is not None and
                                math.degrees(orientation_rms) <= 5.0,
        'ee_tilt': ee_rms is not None and math.degrees(ee_rms) <= 3.0,
    }
    if chassis_rms is not None and math.degrees(chassis_rms) >= 1.0:
        gates['tilt_reduction'] = tilt_ratio is not None and tilt_ratio <= 0.50
    else:
        gates['tilt_reduction'] = None

    report = {
        'result': 'PASS' if all(value is not False for value in gates.values()) else 'FAIL',
        'bag': str(bag_path),
        'expected_travel_m': args.expected_travel,
        'travel_m': travel,
        'target_message_count': target_count,
        'command_count': len(command_times),
        'command_rate_hz': command_rate,
        'max_command_gap_s': max_command_gap,
        'servo_status_codes': sorted(set(status_codes)),
        'tracking_position_rms_m': position_rms,
        'tracking_orientation_rms_deg': (
            math.degrees(orientation_rms) if orientation_rms is not None else None
        ),
        'chassis_tilt_rms_deg': (
            math.degrees(chassis_rms) if chassis_rms is not None else None
        ),
        'chassis_roll_rms_deg': (
            math.degrees(rms(chassis_roll)) if chassis_roll else None
        ),
        'chassis_pitch_rms_deg': (
            math.degrees(rms(chassis_pitch)) if chassis_pitch else None
        ),
        'end_effector_tilt_rms_deg': (
            math.degrees(ee_rms) if ee_rms is not None else None
        ),
        'end_effector_roll_rms_deg': (
            math.degrees(rms(ee_roll)) if ee_roll else None
        ),
        'end_effector_pitch_rms_deg': (
            math.degrees(rms(ee_pitch)) if ee_pitch else None
        ),
        'tilt_rms_ratio': tilt_ratio,
        'gates': gates,
        'notes': [
            'IMU-only roll/pitch compensation is evaluated.',
            'Tilt metrics remove common world-yaw changes before roll/pitch evaluation.',
            'Independent low-frequency chassis heave is not an acceptance gate.',
            'tilt_reduction is informational when chassis RMS tilt is below 1 degree.',
        ],
    }

    rendered = json.dumps(report, indent=2, sort_keys=True)
    print(rendered)
    if args.output:
        Path(args.output).write_text(rendered + '\n', encoding='utf-8')
    return 0 if report['result'] == 'PASS' else 2


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:  # concise CLI diagnostic for field testing
        print(f'hardware_stability_report: {error}', file=sys.stderr)
        sys.exit(1)
