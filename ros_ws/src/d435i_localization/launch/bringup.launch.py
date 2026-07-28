import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Namespace to push the whole IMU chain under, if any',
    )

    # Measured base_link -> camera_link mount offset: 11 in (0.2794 m) behind
    # base_link, 1 in (0.0254 m) above it, laterally centred, mounted level,
    # lens pointing at the rear of the robot (yaw = pi).
    #
    # The yaw = pi only flips the gyro's x/y axes; z (yaw rate) passes through
    # unchanged, so rear-facing costs the EKF nothing. Pitch is the dangerous
    # one -- it leaks pitch rate into yaw rate at sin(pitch), and the D435i is
    # the only gyro on this robot, so nothing would correct it. Confirmed 0.
    camera_x_arg = DeclareLaunchArgument('camera_x', default_value='-0.2794')
    camera_y_arg = DeclareLaunchArgument('camera_y', default_value='0.0')
    camera_z_arg = DeclareLaunchArgument('camera_z', default_value='0.0254')
    camera_roll_arg = DeclareLaunchArgument('camera_roll', default_value='0.0')
    camera_pitch_arg = DeclareLaunchArgument('camera_pitch', default_value='0.0')
    camera_yaw_arg = DeclareLaunchArgument('camera_yaw', default_value='3.14159265358979')

    # Fixed goal pose parented to odom, so it holds still while the robot
    # drives. Default is 0.5 m to the robot's right at boot (-Y is right under
    # REP-103), level with base_link. odom's origin is the power-on pose, so
    # this is relative to wherever the stack started, not a fixed spot on Earth.
    # The Clearpath stack prefixes frame ids with the robot namespace
    # (a200_0000/odom), so on real hardware this needs overriding or
    # target_frame ends up on a tree disconnected from the robot.
    target_parent_arg = DeclareLaunchArgument(
        'target_parent_frame',
        default_value='odom',
        description='Parent frame for target_frame; use a200_0000/odom on the real A200',
    )
    target_x_arg = DeclareLaunchArgument('target_x', default_value='0.0')
    target_y_arg = DeclareLaunchArgument('target_y', default_value='-0.5')
    target_z_arg = DeclareLaunchArgument('target_z', default_value='0.0')
    target_roll_arg = DeclareLaunchArgument('target_roll', default_value='0.0')
    target_pitch_arg = DeclareLaunchArgument('target_pitch', default_value='0.0')
    target_yaw_arg = DeclareLaunchArgument('target_yaw', default_value='0.0')

    realsense_launch_dir = os.path.join(
        get_package_share_directory('realsense2_camera'), 'launch'
    )

    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(realsense_launch_dir, 'rs_launch.py')
        ),
        launch_arguments={
            # Depth/color/infra disabled: this stack only consumes the IMU
            # (madgwick + EKF below), and on the USB 2.1 link this camera
            # enumerates at, running UVC (depth/color/infra) concurrently
            # with the HID motion module oversubscribes the bus -- it kills
            # the Motion Module and trips the UVC streamer watchdog. See
            # debug/IMU_DEBUG_LOG.md.
            'enable_depth': 'false',
            'enable_color': 'false',
            'enable_infra': 'false',
            'enable_infra1': 'false',
            'enable_infra2': 'false',
            'enable_gyro': 'true',
            'enable_accel': 'true',
            'unite_imu_method': '2',  # 0=none, 1=copy, 2=linear_interpolation (integer param, not the name)
        }.items(),
    )

    # realsense publishes camera_link -> ... -> camera_imu_optical_frame itself
    # (visible in /tf_static); this closes the chain from base_link.
    base_link_to_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_camera',
        arguments=[
            '--x', LaunchConfiguration('camera_x'),
            '--y', LaunchConfiguration('camera_y'),
            '--z', LaunchConfiguration('camera_z'),
            '--roll', LaunchConfiguration('camera_roll'),
            '--pitch', LaunchConfiguration('camera_pitch'),
            '--yaw', LaunchConfiguration('camera_yaw'),
            '--frame-id', 'base_link',
            '--child-frame-id', 'camera_link',
        ],
    )

    # Second branch off odom. odom -> base_link moves as the EKF updates,
    # odom -> target_frame does not, so base_link -> target_frame gives the
    # robot's range and bearing to the target for free via lookupTransform.
    odom_to_target = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='odom_to_target',
        arguments=[
            '--x', LaunchConfiguration('target_x'),
            '--y', LaunchConfiguration('target_y'),
            '--z', LaunchConfiguration('target_z'),
            '--roll', LaunchConfiguration('target_roll'),
            '--pitch', LaunchConfiguration('target_pitch'),
            '--yaw', LaunchConfiguration('target_yaw'),
            '--frame-id', LaunchConfiguration('target_parent_frame'),
            '--child-frame-id', 'target_frame',
        ],
    )

    madgwick_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter_madgwick_node',
        parameters=[{
            'use_mag': False,
            'publish_tf': False,
        }],
        remappings=[
            ('imu/data_raw', 'camera/camera/imu'),
        ],
    )

    ekf_config_path = os.path.join(
        get_package_share_directory('d435i_localization'), 'config', 'ekf.yaml'
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config_path],
    )

    imu_chain = GroupAction([
        PushRosNamespace(LaunchConfiguration('namespace')),
        realsense_launch,
        base_link_to_camera,
        odom_to_target,
        madgwick_node,
        ekf_node,
    ])

    return LaunchDescription([
        namespace_arg,
        camera_x_arg,
        camera_y_arg,
        camera_z_arg,
        camera_roll_arg,
        camera_pitch_arg,
        camera_yaw_arg,
        target_parent_arg,
        target_x_arg,
        target_y_arg,
        target_z_arg,
        target_roll_arg,
        target_pitch_arg,
        target_yaw_arg,
        imu_chain,
    ])
