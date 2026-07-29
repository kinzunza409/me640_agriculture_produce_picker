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

RViz has one TF listener, so tf_static_relay copies the global static
transforms into the robot's tree and RViz listens there. Only static transforms
are bridged; odom -> base_link is left to the platform EKF, because bringup's
D435i EKF publishes that same edge on the global /tf and merging the two would
have them fight over the robot's pose.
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
        executable='tf_static_relay',
        name='tf_static_relay',
        parameters=[{
            'input_topic': LaunchConfiguration('static_tf_source'),
            'output_topic': 'tf_static',
            'exclude_child_frames': ['top_plate_link'],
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
        rviz,
    ])

    return LaunchDescription([
        namespace_arg,
        rviz_config_arg,
        static_tf_source_arg,
        viz_group,
    ])
