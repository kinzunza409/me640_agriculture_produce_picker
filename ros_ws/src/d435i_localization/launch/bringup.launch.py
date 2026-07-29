import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    # This namespace is narrower than it looks: PushRosNamespace at the bottom
    # moves node names and ordinary topics (camera/camera/imu, imu/data,
    # odometry/filtered), but NOT tf. tf2's broadcasters publish to the
    # absolute /tf and /tf_static, so every transform this file produces --
    # base_link -> camera_link, odom -> target_frame, the realsense optical
    # frames, and the EKF's odom -> base_link -- lands on the global topics
    # whatever `namespace` is set to. Confirmed by running a bare
    # static_transform_publisher under __ns:=/husky3: its frame arrived on
    # /tf_static, while /husky3/tf_static never saw it (the node name did get
    # namespaced). Namespacing tf takes an explicit ('/tf', 'tf') remapping on
    # each node -- read the note above ekf_node before adding one.
    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Namespace for the IMU chain node names and topics; does '
                    'not apply to /tf or /tf_static',
    )

    # Husky A200's base_link -> top_plate_link offset: x=0, y=0, z=0.245 m,
    # identity rotation. Confirmed via the Clearpath a200_gen3 Gazebo sim
    # (tf2_echo base_link top_plate_link) rather than measured on husky3 --
    # it's a fixed platform spec (sum of three identity-rotation hops:
    # base_link->default_mount 0.224 + ->top_plate_user_rail_link 0 +
    # ->top_plate_link 0.021), not something that varies per-robot.
    top_plate_x_arg = DeclareLaunchArgument('top_plate_x', default_value='0.0')
    top_plate_y_arg = DeclareLaunchArgument('top_plate_y', default_value='0.0')
    top_plate_z_arg = DeclareLaunchArgument('top_plate_z', default_value='0.245')
    top_plate_roll_arg = DeclareLaunchArgument('top_plate_roll', default_value='0.0')
    top_plate_pitch_arg = DeclareLaunchArgument('top_plate_pitch', default_value='0.0')
    top_plate_yaw_arg = DeclareLaunchArgument('top_plate_yaw', default_value='0.0')

    # Measured top_plate_link -> camera_link mount offset: 11 in (0.2794 m)
    # in front of top_plate_link's origin, 1 in (0.0254 m) above the plate
    # surface (mounted on top of the plate, not the plate's own origin
    # height), laterally centred, mounted level, lens pointing at the front
    # of the robot (yaw = 0). Measured directly against top_plate_link, not
    # derived from the old base_link-relative offset -- this camera sits
    # well above base_link -> top_plate_link's 0.245 m rise, not below it.
    #
    # Front-facing mount (yaw = 0): the D435i's gyro x/y axes line up
    # directly with base_link's, no flip needed. Pitch is still the
    # dangerous axis -- it leaks pitch rate into yaw rate at sin(pitch), and
    # the D435i is the only gyro on this robot, so nothing would correct it.
    # Confirmed 0.
    camera_x_arg = DeclareLaunchArgument('camera_x', default_value='0.2794')
    camera_y_arg = DeclareLaunchArgument('camera_y', default_value='0.0')
    camera_z_arg = DeclareLaunchArgument('camera_z', default_value='0.0254')
    camera_roll_arg = DeclareLaunchArgument('camera_roll', default_value='0.0')
    camera_pitch_arg = DeclareLaunchArgument('camera_pitch', default_value='0.0')
    camera_yaw_arg = DeclareLaunchArgument('camera_yaw', default_value='0.0')

    # Fixed goal pose parented to odom, so it holds still while the robot
    # drives. Default is 0.5 m to the robot's right at boot (-Y is right under
    # REP-103), level with base_link. odom's origin is the power-on pose, so
    # this is relative to wherever the stack started, not a fixed spot on Earth.
    # The plain `odom` default is right on husky3: its Clearpath stack
    # publishes unprefixed frame ids -- the live tree carries base_link, odom,
    # front_left_wheel_link and friends, with the robot namespace appearing in
    # the topic name (/husky3/tf) rather than inside the frame ids. Override
    # this only on a robot that really does prefix them (a200_0000/odom on some
    # Clearpath configurations); pointing it at a frame the robot does not
    # publish strands target_frame on a tree disconnected from the robot.
    target_parent_arg = DeclareLaunchArgument(
        'target_parent_frame',
        default_value='odom',
        description='Parent frame for target_frame; odom on husky3, override '
                    'only where the robot publishes prefixed frame ids',
    )
    target_x_arg = DeclareLaunchArgument('target_x', default_value='0.0')
    target_y_arg = DeclareLaunchArgument('target_y', default_value='-0.5')
    target_z_arg = DeclareLaunchArgument('target_z', default_value='0.0')
    target_roll_arg = DeclareLaunchArgument('target_roll', default_value='0.0')
    target_pitch_arg = DeclareLaunchArgument('target_pitch', default_value='0.0')
    target_yaw_arg = DeclareLaunchArgument('target_yaw', default_value='0.0')

    # husky3's platform EKF (separate from ekf_node below) runs persistently
    # across many bringup.launch.py relaunches, so its odom origin is
    # wherever the platform last powered on -- not "at boot" of this launch,
    # which breaks the target_frame comment's assumption above. Reset it via
    # robot_localization's standard set_pose service (confirmed live as
    # /husky3/set_pose, type robot_localization/srv/SetPose, node-namespace-
    # relative rather than ~/set_pose) so odom lines back up with wherever
    # the robot actually is when this launch starts.
    reset_platform_odom_arg = DeclareLaunchArgument(
        'reset_platform_odom',
        default_value='true',
        description="Reset husky3's platform EKF pose to the origin at launch",
    )
    platform_set_pose_service_arg = DeclareLaunchArgument(
        'platform_set_pose_service',
        default_value='/husky3/set_pose',
        description="husky3 platform EKF's set_pose service name",
    )

    # Stage 2's wheel-odometry source for ekf.yaml's odom0. Absolute and
    # husky3-specific, so it lives here beside the other robot-specific names
    # rather than being baked into ekf.yaml (which stays robot-agnostic and
    # refers to it by the relative name odom/wheel).
    #
    # Only the TWIST of this message is consumed -- odom0_config fuses vx/vy and
    # nothing else -- so the platform's odom origin, and whether it has ever
    # been reset, is irrelevant to this filter.
    wheel_odom_topic_arg = DeclareLaunchArgument(
        'wheel_odom_topic',
        default_value='/husky3/platform/odom',
        description="Wheel odometry topic fused as ekf.yaml's odom0 (twist only)",
    )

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

    # Hardcoded rather than relayed from husky3's own tree: this is a fixed
    # platform spec with identity rotation (see top_plate_* args above), so it
    # doesn't need to track husky3's live robot_state_publisher. A relay would
    # also create a second authority for this same edge wherever
    # odom_viz.launch.py bridges bringup's tf onto husky3's tree -- that
    # launch file excludes top_plate_link from its relay for this reason.
    base_link_to_top_plate = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_top_plate',
        arguments=[
            '--x', LaunchConfiguration('top_plate_x'),
            '--y', LaunchConfiguration('top_plate_y'),
            '--z', LaunchConfiguration('top_plate_z'),
            '--roll', LaunchConfiguration('top_plate_roll'),
            '--pitch', LaunchConfiguration('top_plate_pitch'),
            '--yaw', LaunchConfiguration('top_plate_yaw'),
            '--frame-id', 'base_link',
            '--child-frame-id', 'top_plate_link',
        ],
    )

    # realsense publishes camera_link -> ... -> camera_imu_optical_frame itself
    # (visible in /tf_static); this closes the chain from top_plate_link.
    top_plate_to_camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='top_plate_to_camera',
        arguments=[
            '--x', LaunchConfiguration('camera_x'),
            '--y', LaunchConfiguration('camera_y'),
            '--z', LaunchConfiguration('camera_z'),
            '--roll', LaunchConfiguration('camera_roll'),
            '--pitch', LaunchConfiguration('camera_pitch'),
            '--yaw', LaunchConfiguration('camera_yaw'),
            '--frame-id', 'top_plate_link',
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

    # ekf.yaml sets publish_tf: true, so this node broadcasts a dynamic tf edge
    # off odom -- and husky3's platform runs its own EKF broadcasting odom ->
    # base_link. Two things keep those apart:
    #
    #  1. Different topics: the platform's lands on /husky3/tf, this one on the
    #     global /tf (see the tf note by namespace_arg).
    #  2. Consumers pick a side. This filter is the POSE AUTHORITY for
    #     visualization: odom_viz.launch.py points RViz at the global /tf and
    #     imports only the platform's model links, explicitly dropping the
    #     platform's competing odom -> base_link at the boundary.
    #
    # So the two never meet on one topic, and the one edge they both claim is
    # filtered where the trees join rather than here. If you change which filter
    # owns odom -> base_link, odom_viz.launch.py's platform_links_relay
    # exclusion has to change with it -- they are two halves of one decision.
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config_path],
        remappings=[
            ('odom/wheel', LaunchConfiguration('wheel_odom_topic')),
        ],
    )

    # Standalone one-shot call, not part of imu_chain: it targets husky3's own
    # platform EKF via an absolute service name, unaffected by the
    # PushRosNamespace below either way, and isn't conceptually part of the
    # camera/IMU chain.
    reset_platform_odom_node = Node(
        package='d435i_localization',
        executable='reset_platform_odom',
        name='reset_platform_odom',
        parameters=[{
            'service_name': LaunchConfiguration('platform_set_pose_service'),
            'frame_id': LaunchConfiguration('target_parent_frame'),
        }],
        condition=IfCondition(LaunchConfiguration('reset_platform_odom')),
        output='screen',
    )

    imu_chain = GroupAction([
        PushRosNamespace(LaunchConfiguration('namespace')),
        realsense_launch,
        base_link_to_top_plate,
        top_plate_to_camera,
        odom_to_target,
        madgwick_node,
        ekf_node,
    ])

    return LaunchDescription([
        namespace_arg,
        top_plate_x_arg,
        top_plate_y_arg,
        top_plate_z_arg,
        top_plate_roll_arg,
        top_plate_pitch_arg,
        top_plate_yaw_arg,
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
        reset_platform_odom_arg,
        platform_set_pose_service_arg,
        wheel_odom_topic_arg,
        reset_platform_odom_node,
        imu_chain,
    ])
