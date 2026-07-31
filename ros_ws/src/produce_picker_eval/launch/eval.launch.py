"""
Full eval run: webcam_aruco.launch.py plus optional `ros2 bag record`.

Includes `webcam_aruco.launch.py` (driver + `aruco_detector` +
`ground_truth_pose_node`, which publishes BOTH `/eval/chassis_pose` and
`/eval/ee_pose` -- see that node's own module docstring) unchanged, and adds
nothing except optional bag recording. There is no separate EE-tracking node
to add here any more: chassis and EE pose-solving live in the one node
`webcam_aruco.launch.py` already starts, so this file's only remaining job
is recording.

SCOPE NOTE: an earlier version of this file additionally launched a
dedicated `ee_pose_node`, on the reading that the task doc's acceptance
criteria pin `webcam_aruco.launch.py` to "driver + detector + chassis pose"
and leave `eval.launch.py` to add EE tracking. Now that chassis and EE
tracking share one node (see `ground_truth_pose_node.py`'s docstring for
why), that distinction no longer exists: `webcam_aruco.launch.py` always
publishes `/eval/ee_pose` too, whenever the EE tag happens to be in frame,
even if you only meant to use it for camera setup/tuning. That's harmless --
`ground_truth_pose_node` publishes nothing on `/eval/ee_pose` for a frame
where the tag isn't visible, so nothing is fabricated -- but it does mean
this file's only remaining differentiator from `webcam_aruco.launch.py` is
recording. Documented here since the previous scope note is no longer
accurate and stale docs are worse than none.
"""

import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from produce_picker_eval.contracts import load_focus_absolute

IDENTITY_POSE_YAML = '[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]'
DEFAULT_VIDEO_DEVICE_BY_ID = (
    '/dev/v4l/by-id/usb-SunplusIT_Inc_Streaming_Webcam_JML20201021V1-video-index0'
)

# Topics captured by the optional `ros2 bag record`. `/imu/data` is the
# madgwick-filtered, gravity-corrected IMU topic `d435i_localization`'s own
# ekf.yaml fuses (its `imu0: imu/data`, resolved unnamespaced -- confirmed by
# reading d435i_localization/launch/bringup.launch.py: default `namespace` is
# '', and imu_filter_madgwick's default output topic `imu/data` is never
# remapped there, only its `imu/data_raw` input is), so recording the same
# topic here lets pose_eval.py cross-check estimator input against ground
# truth on the same channel the estimator actually consumed.
BAG_TOPICS = [
    '/eval/detections',
    '/eval/chassis_pose',
    '/eval/ee_pose',
    '/odometry/filtered',
    '/imu/data',
    '/tf',
    '/tf_static',
]


def _launch_setup(context, *args, **kwargs):
    # bag_name resolved here (not as a plain PathJoinSubstitution at parse
    # time) so '' can fall back to a launch-time timestamp while a supplied
    # name is used exactly as given, with no timestamp appended either way.
    bag_name = LaunchConfiguration('bag_name').perform(context)
    if not bag_name:
        bag_name = 'eval_bag_' + datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    bag_dir = os.path.join(LaunchConfiguration('bag_output_dir').perform(context), bag_name)
    record_bag_process = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', bag_dir] + BAG_TOPICS,
        output='screen',
        condition=IfCondition(LaunchConfiguration('record_bag')),
    )

    return [record_bag_process]


def generate_launch_description():
    default_camera_info_url = 'file://' + os.path.join(
        get_package_share_directory('produce_picker_eval'), 'config', 'camera_info.yaml')
    default_camera_info_npz = os.path.join(
        get_package_share_directory('produce_picker_eval'), 'config', 'camera_info.npz')
    # Same default-computation as webcam_aruco.launch.py -- see its module
    # docstring's FOCUS paragraph. Duplicated (not imported) for the same
    # reason default_camera_info_url is already duplicated here rather than
    # imported: this file's declared arguments must be self-describing via
    # `--show-args` without having to trace into the included file.
    _default_focus = load_focus_absolute(default_camera_info_npz)
    default_focus_absolute = '-1' if _default_focus is None else str(_default_focus)

    # Re-declare every webcam_aruco.launch.py argument here (same names,
    # same defaults) so `--show-args` on THIS file is self-describing, and
    # forward them all into the include below rather than hardcoding.
    forwarded_arg_names = [
        'video_device_by_id', 'image_width', 'image_height', 'framerate', 'pixel_format',
        'camera_info_url', 'targets_yaml', 'constellation_yaml', 'world_t_camera',
        'cube_t_base_link', 'ee_tag_t_ee_frame', 'autofocus', 'focus', 'autoexposure',
        'exposure', 'auto_white_balance', 'white_balance', 'focus_absolute', 'debug_view',
    ]

    declared_arguments = [
        DeclareLaunchArgument(
            'video_device_by_id', default_value=DEFAULT_VIDEO_DEVICE_BY_ID),
        DeclareLaunchArgument('image_width', default_value='1920'),
        DeclareLaunchArgument('image_height', default_value='1080'),
        DeclareLaunchArgument('framerate', default_value='30.0'),
        DeclareLaunchArgument('pixel_format', default_value='mjpeg2rgb'),
        DeclareLaunchArgument('camera_info_url', default_value=default_camera_info_url),
        DeclareLaunchArgument('targets_yaml', default_value=''),
        DeclareLaunchArgument('constellation_yaml', default_value=''),
        DeclareLaunchArgument('world_t_camera', default_value=IDENTITY_POSE_YAML),
        DeclareLaunchArgument('cube_t_base_link', default_value=IDENTITY_POSE_YAML),
        DeclareLaunchArgument('ee_tag_t_ee_frame', default_value=IDENTITY_POSE_YAML),
        DeclareLaunchArgument('autofocus', default_value='false'),
        DeclareLaunchArgument('focus', default_value='-1'),
        DeclareLaunchArgument('autoexposure', default_value='false'),
        DeclareLaunchArgument('exposure', default_value='-1'),
        DeclareLaunchArgument('auto_white_balance', default_value='false'),
        DeclareLaunchArgument('white_balance', default_value='-1'),
        DeclareLaunchArgument('focus_absolute', default_value=default_focus_absolute),
        DeclareLaunchArgument('debug_view', default_value='false'),
        # --- Recording args (the only thing this file adds) ---
        DeclareLaunchArgument(
            'record_bag', default_value='true',
            description='If true, start `ros2 bag record` capturing the topics in BAG_TOPICS.'),
        DeclareLaunchArgument(
            'bag_output_dir', default_value='/tmp/produce_picker_eval_bags',
            description=(
                'Parent directory for recorded bags. Default is container-local '
                '/tmp, which does NOT survive a devcontainer recreate (per this '
                "project's CLAUDE.md) -- point this somewhere durable (e.g. a "
                'bind-mounted workspace path) for a real eval run.')),
        DeclareLaunchArgument(
            'bag_name', default_value='',
            description=(
                "Bag folder name under bag_output_dir. '' (default) auto-names it "
                "'eval_bag_<launch-time timestamp>' so back-to-back runs never "
                'collide. If set (e.g. bag_name:=trial3), the bag is written to '
                'exactly <bag_output_dir>/<bag_name> with no timestamp appended -- '
                'the operator is responsible for not reusing a name, `ros2 bag '
                'record` will refuse to overwrite an existing bag directory.')),
    ]

    webcam_aruco_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                get_package_share_directory('produce_picker_eval'),
                'launch', 'webcam_aruco.launch.py',
            ])
        ),
        launch_arguments=[(name, LaunchConfiguration(name)) for name in forwarded_arg_names],
    )

    return LaunchDescription(
        declared_arguments
        + [
            webcam_aruco_launch,
            OpaqueFunction(function=_launch_setup),
        ]
    )
