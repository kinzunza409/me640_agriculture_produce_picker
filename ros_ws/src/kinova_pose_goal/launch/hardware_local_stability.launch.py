"""Launch D435i roll/pitch stabilization and Kinova MoveIt Servo tracking.

The Kortex robot/ros2_control launch is intentionally separate so hardware
ownership is explicit and can be stopped independently. This launch starts
Kyle's tested D435i IMU source, the stabilized target frame, MoveIt Servo, and
the disabled-by-default pose keeper. It never moves the arm or Husky by itself.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    launch_camera = LaunchConfiguration('launch_camera')

    d435i_imu = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('d435i_localization'), 'launch', 'imu_test.launch.py']
            )
        ),
        launch_arguments={'rviz': 'false'}.items(),
        condition=IfCondition(launch_camera),
    )

    stabilized_frame = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('kinova_pose_goal'), 'launch',
                 'imu_target_frame.launch.py']
            )
        ),
        launch_arguments={
            # Camera ownership stays with d435i_localization above.
            'launch_camera': 'false',
            'launch_madgwick': 'true',
            'publish_mount_tf': 'true',
            'base_frame': 'base_link',
            'target_frame': 'stabilized_target_frame',
            'ee_frame': 'end_effector_link',
            'camera_frame': 'camera_link',
            'camera_x': LaunchConfiguration('camera_x'),
            'camera_y': LaunchConfiguration('camera_y'),
            'camera_z': LaunchConfiguration('camera_z'),
            'camera_roll': LaunchConfiguration('camera_roll'),
            'camera_pitch': LaunchConfiguration('camera_pitch'),
            'camera_yaw': LaunchConfiguration('camera_yaw'),
            'enable_heave_compensation': LaunchConfiguration(
                'enable_heave_compensation'
            ),
            'use_sim_time': 'false',
        }.items(),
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
            'require_recording_marker': 'true',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_ip',
            default_value='192.168.1.10',
            description='Kinova Gen3 IPv4 address used by the MoveIt model.',
        ),
        DeclareLaunchArgument(
            'launch_camera',
            default_value='true',
            choices=['true', 'false'],
            description='Launch Kyle\'s D435i IMU-only source.',
        ),
        DeclareLaunchArgument(
            'enable_heave_compensation',
            default_value='false',
            choices=['true', 'false'],
            description='Experimental bounded IMU Z compensation; keep false first.',
        ),
        DeclareLaunchArgument('camera_x', default_value='0.0'),
        DeclareLaunchArgument('camera_y', default_value='0.0'),
        DeclareLaunchArgument('camera_z', default_value='0.0'),
        DeclareLaunchArgument('camera_roll', default_value='0.0'),
        DeclareLaunchArgument('camera_pitch', default_value='0.0'),
        DeclareLaunchArgument(
            'camera_yaw',
            default_value='3.14159265358979',
            description='Measured rear-facing D435i yaw relative to Husky base_link. '
                        'Override only after a diagnostic-only direction check.',
        ),
        d435i_imu,
        stabilized_frame,
        servo_tracking,
    ])
