"""
Small geometry helpers shared by aruco_detector.py and ground_truth_pose_node.py.

Pure numpy/OpenCV math plus geometry_msgs construction -- no rclpy Node
dependency, so it stays importable (and testable) without spinning a node.
"""

import cv2
from geometry_msgs.msg import Pose
import numpy as np


def rotation_matrix_to_quaternion(R):
    """
    Convert a 3x3 rotation matrix to an (x, y, z, w) quaternion.

    Standard trace-based algorithm (Shepperd's method), branching on the
    largest diagonal/trace term for numerical stability near all rotation
    angles.
    """
    R = np.asarray(R, dtype=float)
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)


def pose_from_matrix(R, t):
    """
    Build a geometry_msgs/Pose from a 3x3 rotation matrix and a translation.

    No axis convention change is applied -- the caller is responsible for
    labelling the resulting pose/frame as an `..._optical_frame` quantity
    per §4.4 and handling OpenCV-optical -> ROS-body conversion with a
    static transform, not by rotating axes here.
    """
    qx, qy, qz, qw = rotation_matrix_to_quaternion(R)
    pose = Pose()
    t = np.asarray(t, dtype=float).ravel()
    pose.position.x, pose.position.y, pose.position.z = (
        float(t[0]), float(t[1]), float(t[2]))
    pose.orientation.x = qx
    pose.orientation.y = qy
    pose.orientation.z = qz
    pose.orientation.w = qw
    return pose


def pose_from_rt(rvec, tvec):
    """
    Build a geometry_msgs/Pose from an OpenCV (rvec, tvec) pair.

    No axis convention change is applied -- the caller is responsible for
    labelling the resulting pose/frame as an `..._optical_frame` quantity
    per §4.4 and handling OpenCV-optical -> ROS-body conversion with a
    static transform, not by rotating axes here.
    """
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float))
    return pose_from_matrix(R, tvec)
