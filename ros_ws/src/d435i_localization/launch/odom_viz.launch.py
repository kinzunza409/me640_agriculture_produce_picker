"""
RViz view of the odom, base_link and target_frame axes plus the robot model.

Run from the linux-gpu container on the laptop, after the Husky's nodes and
bringup.launch.py are already up:

    ros2 launch d435i_localization odom_viz.launch.py

The frames come from two disjoint TF trees and this launch bridges them:

  * The Clearpath platform publishes odom -> base_link, the wheel/chassis links
    and robot_description under the robot namespace, on /husky3/tf(_static).
  * bringup.launch.py publishes odom -> target_frame on the GLOBAL /tf_static.
    Its `namespace` argument does not change that -- tf2 broadcasters use the
    absolute /tf and /tf_static, so PushRosNamespace only renames the node.

RViz has one TF listener, so tf_relay copies the global transforms into the
robot's tree and RViz listens there. Two relays run:

  * static_relay  -- global /tf_static -> /husky3/tf_static, for target_frame
    and the camera frames.
  * imu_pose_relay -- global /tf -> /husky3/tf, DYNAMIC, carrying exactly one
    edge: odom -> base_link_imu, the D435i EKF's attitude estimate.

The dynamic relay is only safe because ekf.yaml sets `base_link_output_frame:
base_link_imu`, so the D435i EKF no longer claims odom -> base_link. The
platform EKF keeps that edge to itself and continues to drive the robot model's
pose; nothing is merged onto a shared edge. The allowlist below enforces that
invariant here too, so a future bringup change cannot quietly leak a competing
odom -> base_link onto the platform's tree.

Why relay rather than just pointing RViz at the global /tf: bringup's EKF fuses
no position or velocity source at all (ekf.yaml has no odom0 and zeroes the
linear rows of imu0_config), so the global tree's only pose is stuck at the
origin. Rendering the robot from it would show a correctly-pitched Husky that
never drives anywhere. Keeping the platform as the pose authority and importing
just the attitude frame gets both: real position AND visible pitch.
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

    static_tf_source_arg = DeclareLaunchArgument(
        'static_tf_source',
        default_value='/tf_static',
        description="Topic carrying bringup's static transforms (target_frame, camera_link)",
    )

    dynamic_tf_source_arg = DeclareLaunchArgument(
        'dynamic_tf_source',
        default_value='/tf',
        description="Topic carrying bringup's dynamic transforms (odom -> base_link_imu)",
    )

    # Copies the global static transforms into the robot's tree so a single RViz
    # TF listener sees target_frame and the robot model together. The output
    # topic is relative, so PushRosNamespace resolves it to <namespace>/tf_static.
    #
    # top_plate_link is excluded: bringup.launch.py now hardcodes its own
    # base_link -> top_plate_link static transform (to reparent camera_link),
    # and husky3's own robot_state_publisher already publishes that same edge
    # natively on this tree. Relaying bringup's copy on top would put two
    # authorities on one edge -- exactly what this file's docstring already
    # avoids for odom -> base_link.
    tf_static_relay = Node(
        package='d435i_localization',
        executable='tf_relay',
        name='tf_static_relay',
        parameters=[{
            'input_topic': LaunchConfiguration('static_tf_source'),
            'output_topic': 'tf_static',
            'latched': True,
            'exclude_child_frames': ['top_plate_link'],
        }],
        output='screen',
    )

    # The D435i EKF's attitude estimate, imported onto the platform's tree so
    # the "base_link_imu axis" display in odom_viz.rviz has something to draw.
    #
    # include_child_frames is an ALLOWLIST, and base_link is deliberately not on
    # it. The global /tf should carry only odom -> base_link_imu today, but this
    # relay is the one place where a stray odom -> base_link could land on the
    # platform's tree and start a tug-of-war over the robot's pose -- so the
    # invariant is enforced here rather than assumed of the upstream topic.
    imu_pose_relay = Node(
        package='d435i_localization',
        executable='tf_relay',
        name='imu_pose_relay',
        parameters=[{
            'input_topic': LaunchConfiguration('dynamic_tf_source'),
            'output_topic': 'tf',
            'latched': False,
            'include_child_frames': ['base_link_imu'],
        }],
        output='screen',
    )

    # Same remapping idiom clearpath_viz uses: inside the pushed namespace the
    # relative 'tf'/'tf_static' resolve to /<namespace>/tf(_static), which is
    # where the platform actually publishes. Without this RViz would subscribe
    # to the absolute /tf, which has no publishers, and render nothing.
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ],
        output='screen',
    )

    viz_group = GroupAction([
        PushRosNamespace(LaunchConfiguration('namespace')),
        tf_static_relay,
        imu_pose_relay,
        rviz,
    ])

    return LaunchDescription([
        namespace_arg,
        rviz_config_arg,
        static_tf_source_arg,
        dynamic_tf_source_arg,
        viz_group,
    ])
