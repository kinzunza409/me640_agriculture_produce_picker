"""Launch Kyle's fused target frame and the disabled Kinova pose tracker.

The Kortex driver/MoveIt bringup remains a separate process so hardware
ownership is explicit. This launch never enables Servo and cannot move either
robot by itself.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    fused_target = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('d435i_localization'), 'launch', 'bringup.launch.py']
            )
        ),
        launch_arguments={
            # Keep Kyle's current, measured convention: the D435i faces the
            # Husky +X direction.  The rear-facing conversion belongs only on
            # the Husky-to-Gen3 mount edge below; applying pi here as well
            # reverses roll/pitch compensation.
            'camera_yaw': LaunchConfiguration('camera_yaw'),
            'reset_platform_odom': 'false',
            'target_parent_frame': 'odom',
            'target_x': '0.0',
            'target_y': '0.0',
            'target_z': '0.0',
        }.items(),
    )

    # Kyle's EKF publishes odom -> base_link_imu. This fixed edge converts the
    # Husky coordinate convention into the physical Gen3 mount convention.
    # The Gen3 is mounted rear-facing, hence yaw=pi. The origin is the standard
    # top-plate mount used by the project's Clearpath configuration.
    kinova_mount = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='husky_to_kinova_mount',
        arguments=[
            '--x', LaunchConfiguration('arm_mount_x'),
            '--y', LaunchConfiguration('arm_mount_y'),
            '--z', LaunchConfiguration('arm_mount_z'),
            '--roll', LaunchConfiguration('arm_mount_roll'),
            '--pitch', LaunchConfiguration('arm_mount_pitch'),
            '--yaw', LaunchConfiguration('arm_mount_yaw'),
            '--frame-id', 'base_link_imu',
            '--child-frame-id', 'kinova_mount_frame',
        ],
    )

    # Join Kyle's Husky/IMU tree to the Kortex planning tree.  The Kortex
    # bringup publishes world -> base_link at identity; kinova_mount_frame is
    # the same physical Gen3 base expressed from the moving Husky chain.
    planning_tree_bridge = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='kinova_mount_to_kortex_world',
        arguments=[
            '--x', '0.0', '--y', '0.0', '--z', '0.0',
            '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
            '--frame-id', 'kinova_mount_frame',
            '--child-frame-id', 'world',
        ],
    )

    servo_tracking = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('kinova_pose_goal'), 'launch',
                 'servo_tracking.launch.py']
            )
        ),
        launch_arguments={
            'robot_ip': LaunchConfiguration('robot_ip'),
            'use_fake_hardware': 'false',
            'use_internal_bus_gripper_comm': 'true',
            'require_recording_marker': LaunchConfiguration(
                'require_recording_marker'
            ),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='192.168.1.10'),
        DeclareLaunchArgument(
            'require_recording_marker', default_value='true',
            choices=['true', 'false'],
        ),
        DeclareLaunchArgument(
            'camera_yaw', default_value='0.0',
            description='D435i yaw relative to Husky base; Kyle main uses front-facing 0.',
        ),
        DeclareLaunchArgument('arm_mount_x', default_value='0.0'),
        DeclareLaunchArgument('arm_mount_y', default_value='0.0'),
        DeclareLaunchArgument('arm_mount_z', default_value='0.245'),
        DeclareLaunchArgument('arm_mount_roll', default_value='0.0'),
        DeclareLaunchArgument('arm_mount_pitch', default_value='0.0'),
        DeclareLaunchArgument(
            'arm_mount_yaw', default_value='3.141592653589793',
            description='Rear-facing Gen3 mount yaw relative to Husky +X.',
        ),
        fused_target,
        kinova_mount,
        planning_tree_bridge,
        servo_tracking,
    ])
