"""
Reset the Husky platform EKF pose once.

This one-shot call aligns odom's origin with this launch's start pose instead
of wherever the platform's odom has
drifted to since husky3 last powered on. See bringup.launch.py's
target_parent_frame comment: target_frame is meant to sit "0.5 m to the
robot's right at boot" -- of *this* launch, not husky3's.

Only the platform's odom is reset here. This package's own D435i EKF
(ekf_filter_node in bringup.launch.py) already starts at zero state every
launch since it's a fresh process -- nothing to reset there.
"""

import sys

import rclpy
from rclpy.node import Node
from robot_localization.srv import SetPose


class ResetPlatformOdom(Node):

    def __init__(self):
        super().__init__('reset_platform_odom')

        self.declare_parameter('service_name', '/husky3/set_pose')
        self.declare_parameter('frame_id', 'odom')

        self._frame_id = self.get_parameter('frame_id').value
        self._client = self.create_client(SetPose, self.get_parameter('service_name').value)

    def reset(self):
        if not self._client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                f'{self._client.srv_name} not available after 10s -- platform odom NOT reset'
            )
            return False

        request = SetPose.Request()
        request.pose.header.frame_id = self._frame_id
        request.pose.header.stamp = self.get_clock().now().to_msg()
        request.pose.pose.pose.orientation.w = 1.0
        # Small, non-zero diagonal: matches the EKF's own startup uncertainty
        # instead of claiming the reset pose is known exactly (a true-zero
        # covariance is a degenerate state for the filter's next update).
        for i in (0, 7, 14, 21, 28, 35):
            request.pose.pose.covariance[i] = 1e-3

        future = self._client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        if future.result() is None:
            self.get_logger().error('set_pose call did not complete -- platform odom NOT reset')
            return False

        self.get_logger().info(f'Reset platform odom to origin via {self._client.srv_name}')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = ResetPlatformOdom()
    try:
        ok = node.reset()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
