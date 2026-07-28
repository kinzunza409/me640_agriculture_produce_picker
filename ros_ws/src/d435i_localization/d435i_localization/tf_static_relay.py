"""
Relay static transforms from one /tf_static topic onto another.

Why this exists: tf2 broadcasters always publish to the absolute /tf and
/tf_static, so PushRosNamespace does not move them. bringup.launch.py therefore
puts odom -> target_frame (and base_link -> camera_link) on the GLOBAL
/tf_static, while the Clearpath platform publishes its own tree -- including the
frames the robot model is built from -- on /husky3/tf_static. RViz has a single
TF listener and cannot subscribe to both, so one side has to be copied into the
other.

Only STATIC transforms are relayed. The dynamic /tf is deliberately left alone:
the platform EKF and bringup's D435i EKF both publish odom -> base_link, and
merging those would leave two publishers fighting over the same edge.

Every transform seen is accumulated and the whole set is republished on each
update. A transient-local publisher only latches its most recent message, so
forwarding messages one at a time would leave a late-joining RViz with just the
last static transform instead of all of them.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


def _static_tf_qos():
    """
    Build the QoS profile tf2's static broadcaster and listener use.

    Static transforms are published once and latched, so a volatile publisher
    would be silently incompatible with tf2's transient-local subscription and
    deliver nothing to anyone who joins later.
    """
    return QoSProfile(
        depth=100,
        history=HistoryPolicy.KEEP_LAST,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )


class TfStaticRelay(Node):

    def __init__(self):
        super().__init__('tf_static_relay')

        self.declare_parameter('input_topic', '/tf_static')
        self.declare_parameter('output_topic', 'tf_static')
        self.declare_parameter('exclude_child_frames', [''])

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self._excluded = {
            frame for frame in self.get_parameter('exclude_child_frames').value if frame
        }

        # Keyed by child_frame_id: a child frame has exactly one parent, so a
        # re-sent transform replaces the old one rather than accumulating.
        self._transforms = {}

        qos = _static_tf_qos()
        self._pub = self.create_publisher(TFMessage, output_topic, qos)
        self._sub = self.create_subscription(TFMessage, input_topic, self._on_tf, qos)

        # Resolved names, so the log says which topics are actually in play
        # after namespace/remapping rather than the parameter defaults.
        self.get_logger().info(
            f'Relaying static transforms: {self._sub.topic_name} -> {self._pub.topic_name}'
        )
        if self._excluded:
            self.get_logger().info(f'Excluding child frames: {sorted(self._excluded)}')

    def _on_tf(self, msg):
        changed = False
        for transform in msg.transforms:
            if transform.child_frame_id in self._excluded:
                continue
            known = self._transforms.get(transform.child_frame_id)
            if known is None:
                self.get_logger().info(
                    f'Relaying {transform.header.frame_id} -> {transform.child_frame_id}'
                )
            self._transforms[transform.child_frame_id] = transform
            changed = True

        if changed:
            self._pub.publish(TFMessage(transforms=list(self._transforms.values())))


def main(args=None):
    rclpy.init(args=args)
    node = TfStaticRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
