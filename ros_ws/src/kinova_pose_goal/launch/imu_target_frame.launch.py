import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = get_package_share_directory('kinova_pose_goal')
    launch_camera = LaunchConfiguration('launch_camera')
    launch_madgwick = LaunchConfiguration('launch_madgwick')
    publish_mount_tf = LaunchConfiguration('publish_mount_tf')
    use_sim_time = ParameterValue(
        LaunchConfiguration('use_sim_time'), value_type=bool
    )
    enable_heave = ParameterValue(
        LaunchConfiguration('enable_heave_compensation'), value_type=bool
    )

    arguments = [
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('target_frame', default_value='stabilized_target_frame'),
        DeclareLaunchArgument('ee_frame', default_value='end_effector_link'),
        DeclareLaunchArgument('camera_frame', default_value='camera_link'),
        DeclareLaunchArgument('launch_camera', default_value='true'),
        DeclareLaunchArgument('launch_madgwick', default_value='true'),
        DeclareLaunchArgument('publish_mount_tf', default_value='true'),
        DeclareLaunchArgument('imu_raw_topic', default_value='/camera/camera/imu'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('enable_heave_compensation', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('camera_x', default_value='0.0'),
        DeclareLaunchArgument('camera_y', default_value='0.0'),
        DeclareLaunchArgument('camera_z', default_value='0.0'),
        DeclareLaunchArgument('camera_roll', default_value='0.0'),
        DeclareLaunchArgument('camera_pitch', default_value='0.0'),
        # D435i and Gen3 both face pi radians from Husky forward, so their
        # provisional relative yaw is zero. Override this launch argument if
        # the measured mounting transform differs.
        DeclareLaunchArgument('camera_yaw', default_value='0.0'),
    ]

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py']
            )
        ),
        launch_arguments={
            'enable_gyro': 'true',
            'enable_accel': 'true',
            'unite_imu_method': '2',
            'enable_color': 'false',
            'enable_depth': 'false',
            'enable_infra1': 'false',
            'enable_infra2': 'false',
            'pointcloud.enable': 'false',
        }.items(),
        condition=IfCondition(launch_camera),
    )

    mount_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_d435i',
        arguments=[
            '--x', LaunchConfiguration('camera_x'),
            '--y', LaunchConfiguration('camera_y'),
            '--z', LaunchConfiguration('camera_z'),
            '--roll', LaunchConfiguration('camera_roll'),
            '--pitch', LaunchConfiguration('camera_pitch'),
            '--yaw', LaunchConfiguration('camera_yaw'),
            '--frame-id', LaunchConfiguration('base_frame'),
            '--child-frame-id', LaunchConfiguration('camera_frame'),
        ],
        condition=IfCondition(publish_mount_tf),
    )

    madgwick = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter_madgwick_node',
        parameters=[{
            'use_mag': False,
            'publish_tf': False,
            'world_frame': 'enu',
            'use_sim_time': use_sim_time,
        }],
        remappings=[
            ('imu/data_raw', LaunchConfiguration('imu_raw_topic')),
            ('imu/data', LaunchConfiguration('imu_topic')),
        ],
        condition=IfCondition(launch_madgwick),
    )

    target_frame = Node(
        package='kinova_pose_goal',
        executable='imu_target_frame_node',
        name='imu_target_frame',
        parameters=[
            os.path.join(package_share, 'config', 'imu_target_frame.yaml'),
            {'base_frame': LaunchConfiguration('base_frame')},
            {'target_frame': LaunchConfiguration('target_frame')},
            {'ee_frame': LaunchConfiguration('ee_frame')},
            {'imu_topic': LaunchConfiguration('imu_topic')},
            {'enable_heave_compensation': enable_heave},
            {'use_sim_time': use_sim_time},
        ],
        output='screen',
    )

    return LaunchDescription(arguments + [realsense, mount_tf, madgwick, target_frame])
