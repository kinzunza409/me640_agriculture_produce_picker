"""
RViz view of the odom, base_link and target_frame axes plus the robot model.

Run from the linux-gpu container on the laptop, after the Husky's nodes and
bringup.launch.py are already up:

    ros2 launch d435i_localization odom_viz.launch.py

THE ROBOT'S POSE HERE COMES FROM d435i_localization, NOT FROM THE PLATFORM.
RViz listens to the GLOBAL /tf, where bringup.launch.py's ekf_filter_node
publishes odom -> base_link. So the robot model and the odom/base_link axes move
according to this package's estimate, pitch included.

The frames still come from two trees, but the bridge now runs the other way:

  * bringup.launch.py (this package) publishes odom -> base_link, plus
    odom -> target_frame and the camera chain, on the GLOBAL /tf(_static).
    Its `namespace` argument does not change that -- tf2 broadcasters use the
    absolute /tf and /tf_static, so PushRosNamespace only renames the node.
  * The Clearpath platform publishes its own odom -> base_link, the wheel and
    chassis links, and robot_description under /husky3/tf(_static).

RViz has one TF listener, so two relays import the platform's tree into the
global one -- everything the robot MODEL needs, and nothing else:

  * platform_static_relay -- /husky3/tf_static -> /tf_static, the chassis
    links. Excludes top_plate_link, which bringup already publishes globally.
  * platform_links_relay  -- /husky3/tf -> /tf, DYNAMIC, the wheel joints.
    Excludes base_link.

THAT `base_link` EXCLUSION IS THE WHOLE SAFETY PROPERTY. The platform EKF is
still running and still broadcasting its own odom -> base_link on /husky3/tf.
Relaying that edge would put two disagreeing publishers on the one edge RViz
draws the robot from, and the pose would jitter between them. The exclusion
drops it at the boundary, so this works whether or not the platform EKF is
running -- no need to kill it. Do not remove the exclusion to "fix" a missing
robot: if base_link is missing, bringup's EKF is not publishing, and importing
the platform's estimate would hide that rather than fix it.

Consequence worth knowing: there is no longer a fallback. Previously the
platform EKF supplied odom -> base_link and the robot always rendered. Now, if
bringup's ekf_filter_node is down or starved of input, RViz shows no robot at
all. That is intentional -- a visibly missing robot beats a robot silently drawn
from the wrong filter.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='husky3',
        description='Robot namespace whose TF tree RViz should listen to',
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(
            get_package_share_directory('d435i_localization'), 'rviz', 'odom_viz.rviz'
        ),
        description='RViz config to load',
    )

    platform_static_tf_arg = DeclareLaunchArgument(
        'platform_static_tf',
        default_value='/husky3/tf_static',
        description="Platform's static tf topic (chassis links), imported to /tf_static",
    )

    platform_dynamic_tf_arg = DeclareLaunchArgument(
        'platform_dynamic_tf',
        default_value='/husky3/tf',
        description="Platform's dynamic tf topic (wheel joints), imported to /tf",
    )

    # The platform's chassis links, imported into the global tree so the robot
    # model has something to attach to. Both topics are absolute, so this node's
    # position inside the pushed namespace does not affect them.
    #
    # top_plate_link is excluded: bringup.launch.py hardcodes its own
    # base_link -> top_plate_link (to reparent camera_link) onto the global
    # /tf_static already, and husky3's robot_state_publisher publishes that same
    # edge natively. Importing the platform's copy would put two authorities on
    # one edge.
    platform_static_relay = Node(
        package='d435i_localization',
        executable='tf_relay',
        name='platform_static_relay',
        parameters=[{
            'input_topic': LaunchConfiguration('platform_static_tf'),
            'output_topic': '/tf_static',
            'latched': True,
            'exclude_child_frames': ['top_plate_link'],
        }],
        output='screen',
    )

    # The platform's moving wheel joints, so the model's wheels turn.
    #
    # base_link is EXCLUDED, and that exclusion is the safety property this whole
    # file rests on -- see the docstring. The platform EKF is still publishing its
    # own odom -> base_link on this topic; letting it through would put it in
    # direct conflict with bringup's ekf_filter_node over the edge RViz draws the
    # robot from. A denylist is right here (unlike the allowlist this relay
    # replaced): the platform contributes many model links whose names we should
    # not have to enumerate, and exactly one edge we must never accept.
    platform_links_relay = Node(
        package='d435i_localization',
        executable='tf_relay',
        name='platform_links_relay',
        parameters=[{
            'input_topic': LaunchConfiguration('platform_dynamic_tf'),
            'output_topic': '/tf',
            'latched': False,
            'exclude_child_frames': ['base_link'],
        }],
        output='screen',
    )

    # NO tf remappings: RViz subscribes to the absolute /tf and /tf_static, which
    # is where bringup's ekf_filter_node publishes odom -> base_link. That is the
    # point of this launch file -- the pose on screen is this package's estimate.
    #
    # It stays inside PushRosNamespace anyway, because the RobotModel display's
    # "Description Topic" is the relative `robot_description`, which still has to
    # resolve to /<namespace>/robot_description where Clearpath publishes the
    # URDF. Namespace drives robot_description; tf is deliberately left global.
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        output='screen',
    )

    viz_group = GroupAction([
        PushRosNamespace(LaunchConfiguration('namespace')),
        platform_static_relay,
        platform_links_relay,
        rviz,
    ])

    return LaunchDescription([
        namespace_arg,
        rviz_config_arg,
        platform_static_tf_arg,
        platform_dynamic_tf_arg,
        viz_group,
    ])
