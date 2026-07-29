"""
Relay transforms from one tf topic onto another, with per-frame filtering.

Why this exists: tf2 broadcasters always publish to the absolute /tf and
/tf_static, so PushRosNamespace does not move them. bringup.launch.py therefore
puts odom -> target_frame (and base_link -> camera_link) on the GLOBAL
/tf_static, while the Clearpath platform publishes its own tree -- including the
frames the robot model is built from -- on /husky3/tf_static. RViz has a single
TF listener and cannot subscribe to both, so one side has to be copied into the
other.

Two modes, selected by the `latched` parameter:

  * latched=true  (STATIC transforms, the original behaviour). Every transform
    seen is accumulated and the whole set is republished on each update. A
    transient-local publisher only latches its most recent message, so
    forwarding messages one at a time would leave a late-joining RViz with just
    the last static transform instead of all of them.
  * latched=false (DYNAMIC transforms). Volatile QoS and straight passthrough --
    accumulating would republish stale poses at the rate of whichever edge
    updates most often.

THE RULE FOR DYNAMIC RELAYING: never let two publishers end up on one edge.
The platform EKF and bringup's D435i EKF would both claim odom -> base_link,
and merging those would leave them fighting over the robot's pose. Dynamic
relaying is only safe once the two sides publish DISJOINT child frames -- which
is why ekf.yaml sets `base_link_output_frame: base_link_imu`. Use
`include_child_frames` as an allowlist to enforce that at the relay too, rather
than trusting the upstream topic to only ever carry what you expect.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


def _tf_qos(latched):
    """
    Build the QoS profile tf2's broadcaster and listener use.

    Static transforms are published once and latched, so a volatile publisher
    would be silently incompatible with tf2's transient-local subscription and
    deliver nothing to anyone who joins later. Dynamic transforms are the
    opposite: tf2 publishes them volatile, and a transient-local subscription
    would be the incompatible side there.
    """
    return QoSProfile(
        depth=100,
        history=HistoryPolicy.KEEP_LAST,
        durability=(
            DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE
        ),
        reliability=ReliabilityPolicy.RELIABLE,
    )


class TfRelay(Node):

    def __init__(self):
        super().__init__('tf_relay')

        self.declare_parameter('input_topic', '/tf_static')
        self.declare_parameter('output_topic', 'tf_static')
        self.declare_parameter('latched', True)
        self.declare_parameter('exclude_child_frames', [''])
        self.declare_parameter('include_child_frames', [''])

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self._latched = self.get_parameter('latched').value
        self._excluded = {
            frame for frame in self.get_parameter('exclude_child_frames').value if frame
        }
        # Empty allowlist means "no allowlist", not "block everything" -- the
        # static relay wants everything except a couple of named frames.
        self._included = {
            frame for frame in self.get_parameter('include_child_frames').value if frame
        }

        # Keyed by child_frame_id: a child frame has exactly one parent, so a
        # re-sent transform replaces the old one rather than accumulating.
        # Only used in latched mode.
        self._transforms = {}

        qos = _tf_qos(self._latched)
        self._pub = self.create_publisher(TFMessage, output_topic, qos)
        self._sub = self.create_subscription(TFMessage, input_topic, self._on_tf, qos)

        # Resolved names, so the log says which topics are actually in play
        # after namespace/remapping rather than the parameter defaults.
        kind = 'static' if self._latched else 'dynamic'
        self.get_logger().info(
            f'Relaying {kind} transforms: {self._sub.topic_name} -> {self._pub.topic_name}'
        )
        if self._included:
            self.get_logger().info(f'Only relaying child frames: {sorted(self._included)}')
        if self._excluded:
            self.get_logger().info(f'Excluding child frames: {sorted(self._excluded)}')

    def _allowed(self, child_frame_id):
        if child_frame_id in self._excluded:
            return False
        return not self._included or child_frame_id in self._included

    def _on_tf(self, msg):
        allowed = [t for t in msg.transforms if self._allowed(t.child_frame_id)]
        if not allowed:
            return

        if not self._latched:
            self._pub.publish(TFMessage(transforms=allowed))
            return

        for transform in allowed:
            if transform.child_frame_id not in self._transforms:
                self.get_logger().info(
                    f'Relaying {transform.header.frame_id} -> {transform.child_frame_id}'
                )
            self._transforms[transform.child_frame_id] = transform

        self._pub.publish(TFMessage(transforms=list(self._transforms.values())))


def main(args=None):
    rclpy.init(args=args)
    node = TfRelay()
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
