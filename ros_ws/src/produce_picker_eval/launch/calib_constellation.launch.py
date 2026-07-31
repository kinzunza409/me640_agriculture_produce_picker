"""
Turnkey constellation calibration.

Chains `constellation_capture` -> `calibrate_constellation`, with
`rqt_image_view` auto-launched on the live debug feed.

Every parameter is exposed as a launch argument with sensible defaults, so a
real session is one `ros2 launch` invocation instead of remembering the long
`ros2 run` command plus a separate `rqt_image_view` invocation in another
terminal. `calibrate_constellation` only starts after `constellation_capture`
exits (`RegisterEventHandler`/`OnProcessExit`), and only runs at all if
`run_solve:=true` (the default) -- see calib_intrinsics.launch.py for the
matching pattern on the intrinsics side.

Requires intrinsic calibration to already exist (`config/camera_info.npz`) --
constellation_capture.py needs known K/dist. Run calib_intrinsics.launch.py
first if that file doesn't exist yet.

Usage: ros2 launch produce_picker_eval calib_constellation.launch.py
focus_absolute:=128 -- then hold/move the cube in front of the stationary
camera, see the "WHAT TO DO" printout constellation_capture.py itself prints
at startup.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from produce_picker_eval.contracts import load_focus_absolute

DEFAULT_VIDEO_DEVICE_BY_ID = (
    '/dev/v4l/by-id/usb-SunplusIT_Inc_Streaming_Webcam_JML20201021V1-video-index0'
)


def _to_bool(raw):
    return str(raw).strip().lower() in ('true', '1', 'yes')


def _launch_setup(context, *args, **kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    capture_cmd = [
        'ros2', 'run', 'produce_picker_eval', 'constellation_capture',
        '--device', cfg('device'),
        '--width', cfg('width'),
        '--height', cfg('height'),
        '--fourcc', cfg('fourcc'),
        '--out', cfg('detections_out'),
        '--camera-info', cfg('camera_info'),
        '--min-corners', cfg('min_corners'),
        '--min-rot-deg', cfg('min_rot_deg'),
        '--min-trans-m', cfg('min_trans_m'),
        '--sharpness-thresh', cfg('sharpness_thresh'),
        '--max-frames', cfg('max_frames'),
    ]
    focus_absolute = cfg('focus_absolute')
    if focus_absolute != '-1':
        capture_cmd += ['--focus-absolute', focus_absolute]
    if _to_bool(cfg('headless')):
        capture_cmd += ['--headless']
    if cfg('targets'):
        capture_cmd += ['--targets', cfg('targets')]

    capture_process = ExecuteProcess(cmd=capture_cmd, output='screen')
    actions = [capture_process]

    if _to_bool(cfg('run_solve')):
        solve_cmd = [
            'ros2', 'run', 'produce_picker_eval', 'calibrate_constellation',
            '--detections', cfg('detections_out'),
            '--camera-info', cfg('camera_info'),
            '--out', cfg('constellation_out'),
            '--fixed-face', cfg('fixed_face'),
            '--loss', cfg('loss'),
            '--f-scale', cfg('f_scale'),
        ]
        if cfg('targets'):
            solve_cmd += ['--targets', cfg('targets')]
        solve_process = ExecuteProcess(cmd=solve_cmd, output='screen')
        actions.append(RegisterEventHandler(
            OnProcessExit(target_action=capture_process, on_exit=[solve_process])))

    return actions


def generate_launch_description():
    default_camera_info_npz = os.path.join(
        get_package_share_directory('produce_picker_eval'), 'config', 'camera_info.npz')
    default_constellation_out = os.path.join(
        get_package_share_directory('produce_picker_eval'), 'config', 'constellation.yaml')
    # Same default-computation as webcam_aruco.launch.py's FOCUS paragraph --
    # if intrinsic calibration locked a focus value, reuse it automatically
    # so this camera is guaranteed to be at the same focus it was calibrated
    # at (constellation solving needs valid K/dist, which are focus-specific).
    _default_focus = load_focus_absolute(default_camera_info_npz)
    default_focus_absolute = '-1' if _default_focus is None else str(_default_focus)

    declared_arguments = [
        DeclareLaunchArgument(
            'device', default_value=DEFAULT_VIDEO_DEVICE_BY_ID,
            description='Camera by-id path -- see README.md §3.'),
        DeclareLaunchArgument('width', default_value='1920'),
        DeclareLaunchArgument('height', default_value='1080'),
        DeclareLaunchArgument('fourcc', default_value='MJPG'),
        DeclareLaunchArgument(
            'focus_absolute', default_value=default_focus_absolute,
            description=(
                'Defaults to whatever calib_intrinsics.launch.py locked (read from '
                'camera_info.npz), so this automatically matches the calibrated focus -- '
                "see README.md §3's FOCUS paragraph. -1 = do not touch focus.")),
        DeclareLaunchArgument(
            'targets', default_value='',
            description="Pass-through ('' = installed config/targets.yaml)."),
        DeclareLaunchArgument(
            'camera_info', default_value=default_camera_info_npz,
            description='WP1 camera_info .npz -- must already exist, see module docstring.'),
        DeclareLaunchArgument('detections_out', default_value='constellation_detections.json'),
        DeclareLaunchArgument('constellation_out', default_value=default_constellation_out),
        DeclareLaunchArgument('fixed_face', default_value='front'),
        DeclareLaunchArgument(
            'loss', default_value='soft_l1',
            description='soft_l1|huber|linear|cauchy|arctan -- passed to '
                        'scipy.optimize.least_squares.'),
        DeclareLaunchArgument('f_scale', default_value='1.0'),
        DeclareLaunchArgument('min_corners', default_value='4'),
        DeclareLaunchArgument('min_rot_deg', default_value='15.0'),
        DeclareLaunchArgument('min_trans_m', default_value='0.10'),
        DeclareLaunchArgument('sharpness_thresh', default_value='50.0'),
        DeclareLaunchArgument('max_frames', default_value='400'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'run_solve', default_value='true',
            description='If true (default), automatically run calibrate_constellation once '
                        'constellation_capture exits. false = capture only.'),
        DeclareLaunchArgument(
            'debug_view', default_value='true',
            description='If true (default), auto-launch rqt_image_view on '
                        '/eval/constellation_debug_image. Requires a display (X11/Wayland '
                        'forwarding) to actually show a window.'),
    ]

    debug_view_node = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='constellation_debug_view',
        output='screen',
        arguments=['/eval/constellation_debug_image'],
        condition=IfCondition(LaunchConfiguration('debug_view')),
    )

    return LaunchDescription(
        declared_arguments + [debug_view_node, OpaqueFunction(function=_launch_setup)])
