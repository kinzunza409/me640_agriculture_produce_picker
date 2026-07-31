"""
Turnkey intrinsic calibration: chains `focus_tune` -> `calib_capture` -> `calib_solve`.

Every parameter from README.md §4's two hand-typed `ros2 run` commands is
exposed here as a launch argument with the same defaults, so a real session
is one `ros2 launch` invocation instead of two long commands typed by hand.

By default (`tune_focus:=true`) this first runs `focus_tune`, an
interactive live-preview tool for sweeping `focus_absolute` by eye (see
README.md §3's FOCUS paragraph for why a known, fixed value matters). The
value the operator confirms there is fed straight into `calib_capture
--focus-absolute`, so there is no need to already know a good number or
find it via a separate manual v4l2-ctl session first. Pass
`tune_focus:=false focus_absolute:=<value>` to skip tuning and use an
already-known value instead (e.g. re-running a session on an
unmoved/unreplugged camera).

`calib_capture` only starts after `focus_tune` exits with a confirmed
value (cancelling aborts the whole chain, nothing is captured), and
`calib_solve` only starts after `calib_capture` exits (both via
`RegisterEventHandler`/`OnProcessExit`), so an aborted or bad session never
silently triggers the next step on incomplete data. `calib_solve` only
runs at all if `run_solve:=true` (the default).

All three are plain CLI scripts (`ros2 run produce_picker_eval ...`), not
ROS nodes -- this launch file exists purely to save typing/remembering
flags and chaining steps by hand, not to add any ROS wiring that wasn't
already there.

Usage:
    ros2 launch produce_picker_eval calib_intrinsics.launch.py
Reuse a known-good focus without re-tuning:
    ros2 launch produce_picker_eval calib_intrinsics.launch.py \
        tune_focus:=false focus_absolute:=128
Recapture without re-solving (e.g. still tuning gate thresholds), add
run_solve:=false.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration

# Matches webcam_aruco.launch.py's DEFAULT_VIDEO_DEVICE_BY_ID -- kept as an
# independent copy (not imported) since that file is a full node-graph
# launch and this one intentionally has zero dependency on it.
DEFAULT_VIDEO_DEVICE_BY_ID = (
    '/dev/v4l/by-id/usb-SunplusIT_Inc_Streaming_Webcam_JML20201021V1-video-index0'
)


def _to_bool(raw):
    return str(raw).strip().lower() in ('true', '1', 'yes')


def _launch_setup(context, *args, **kwargs):
    def cfg(name):
        return LaunchConfiguration(name).perform(context)

    def build_capture_cmd(focus_value):
        cmd = [
            'ros2', 'run', 'produce_picker_eval', 'calib_capture',
            '--device', cfg('device'),
            '--width', cfg('width'),
            '--height', cfg('height'),
            '--fourcc', cfg('fourcc'),
            '--out', cfg('captures_out'),
            '--min-corners', cfg('min_corners'),
            '--min-rot-deg', cfg('min_rot_deg'),
            '--min-trans-m', cfg('min_trans_m'),
            '--sharpness-thresh', cfg('sharpness_thresh'),
            '--max-frames', cfg('max_frames'),
        ]
        if focus_value is not None and str(focus_value) != '-1':
            cmd += ['--focus-absolute', str(focus_value)]
        if _to_bool(cfg('headless')):
            cmd += ['--headless']
        if cfg('targets'):
            cmd += ['--targets', cfg('targets')]
        return cmd

    def build_solve_actions(capture_process):
        if not _to_bool(cfg('run_solve')):
            return []
        # --captures is the newest timestamped subdir calib_capture.py just
        # wrote -- resolved at chain time (after capture exits), not here,
        # since it doesn't exist yet at launch-parse time. See
        # _make_solve_launcher below.
        solve_cmd = [
            'ros2', 'run', 'produce_picker_eval', 'calib_solve',
            '--out-yaml', cfg('out_yaml'),
            '--out-npz', cfg('out_npz'),
            '--out-plots', cfg('out_plots'),
            '--camera-name', cfg('camera_name'),
        ]
        if cfg('targets'):
            solve_cmd += ['--targets', cfg('targets')]
        if _to_bool(cfg('force')):
            solve_cmd += ['--force']
        if _to_bool(cfg('allow_k3')):
            solve_cmd += ['--allow-k3']

        solve_process = OpaqueFunction(
            function=_make_solve_launcher(cfg('captures_out'), solve_cmd))
        return [RegisterEventHandler(
            OnProcessExit(target_action=capture_process, on_exit=[solve_process]))]

    if _to_bool(cfg('tune_focus')):
        tune_out = cfg('focus_tune_file')
        tune_cmd = [
            'ros2', 'run', 'produce_picker_eval', 'focus_tune',
            '--device', cfg('device'),
            '--width', cfg('width'),
            '--height', cfg('height'),
            '--fourcc', cfg('fourcc'),
            '--out', tune_out,
        ]
        if cfg('focus_absolute') != '-1':
            tune_cmd += ['--initial', cfg('focus_absolute')]

        tune_process = ExecuteProcess(cmd=tune_cmd, output='screen')
        after_tune = OpaqueFunction(function=_make_capture_launcher(
            tune_out, build_capture_cmd, build_solve_actions))
        return [tune_process, RegisterEventHandler(
            OnProcessExit(target_action=tune_process, on_exit=[after_tune]))]

    capture_process = ExecuteProcess(cmd=build_capture_cmd(cfg('focus_absolute')), output='screen')
    return [capture_process] + build_solve_actions(capture_process)


def _make_capture_launcher(tune_out_path, build_capture_cmd, build_solve_actions):
    """
    Build the OnProcessExit callback that starts calib_capture after focus_tune.

    Reads the focus_absolute value focus_tune.py wrote to `tune_out_path`;
    a missing file means the operator cancelled (focus_tune.py exits
    nonzero and writes nothing in that case), so this raises rather than
    silently capturing with an unknown/unlocked focus.
    """
    def _run_capture(context, *args, **kwargs):
        import json
        import pathlib
        path = pathlib.Path(tune_out_path)
        if not path.is_file():
            raise RuntimeError(
                f'tune_focus:=true but {path} was not written -- focus_tune must have been '
                'cancelled or failed; check its output above. Re-run with tune_focus:=false '
                'focus_absolute:=<value> to skip tuning if you already know a good value.')
        focus_value = json.loads(path.read_text())['focus_absolute']
        print(f'[calib_intrinsics.launch.py] focus tuned -> focus_absolute={focus_value}')
        capture_process = ExecuteProcess(
            cmd=build_capture_cmd(focus_value), output='screen')
        return [capture_process] + build_solve_actions(capture_process)
    return _run_capture


def _make_solve_launcher(captures_root, solve_cmd_prefix):
    """
    Build the OnProcessExit callback that starts calib_solve.

    Resolves the just-written capture directory (calib_capture.py names it
    by launch-time timestamp, which doesn't exist until capture has actually
    run).
    """
    def _run_solve(context, *args, **kwargs):
        import pathlib
        root = pathlib.Path(captures_root)
        if not root.is_dir():
            raise RuntimeError(
                f'run_solve:=true but {root} does not exist -- calib_capture.py must have '
                'failed before writing any frames; check its output above.')
        subdirs = sorted(p for p in root.iterdir() if p.is_dir())
        if not subdirs:
            raise RuntimeError(
                f'run_solve:=true but {root} has no capture subdirectories -- calib_capture.py '
                'must have exited before accepting any frames (e.g. quit immediately); nothing '
                'to solve.')
        latest = subdirs[-1]
        print(f'[calib_intrinsics.launch.py] calib_capture exited -- solving against {latest}')
        return [ExecuteProcess(
            cmd=solve_cmd_prefix + ['--captures', str(latest)], output='screen')]
    return _run_solve


def generate_launch_description():
    default_out_yaml = os.path.join(
        get_package_share_directory('produce_picker_eval'), 'config', 'camera_info.yaml')
    default_out_npz = os.path.join(
        get_package_share_directory('produce_picker_eval'), 'config', 'camera_info.npz')

    declared_arguments = [
        DeclareLaunchArgument(
            'device', default_value=DEFAULT_VIDEO_DEVICE_BY_ID,
            description='Camera by-id path -- see README.md §3.'),
        DeclareLaunchArgument('width', default_value='1920'),
        DeclareLaunchArgument('height', default_value='1080'),
        DeclareLaunchArgument('fourcc', default_value='MJPG'),
        DeclareLaunchArgument(
            'tune_focus', default_value='true',
            description=(
                'If true (default), run the interactive focus_tune tool first and feed the '
                'value the operator confirms into calib_capture --focus-absolute. If false, '
                'skip tuning and use focus_absolute below directly (as-is, or -1 to not '
                'touch focus at all).')),
        DeclareLaunchArgument(
            'focus_absolute', default_value='-1',
            description=(
                "When tune_focus:=true (default), used only as the tuner's starting value "
                '(-1 = start from whatever the camera currently reads back). When '
                'tune_focus:=false, used directly as the locked capture value (-1 = omit '
                '--focus-absolute entirely, leaving focus whatever the camera already '
                "happens to be at, unverified and unrecorded) -- see README.md §3's FOCUS "
                'paragraph for why a known value matters.')),
        DeclareLaunchArgument(
            'focus_tune_file',
            default_value=os.path.join(
                tempfile.gettempdir(), f'ppe_focus_tune_{os.getpid()}.json'),
            description='Scratch file focus_tune.py writes its confirmed value to, read back '
                        'by this launch file to build the calib_capture command. Not normally '
                        'set by hand.'),
        DeclareLaunchArgument(
            'targets', default_value='',
            description="Pass-through to calib_capture/calib_solve ('' = installed "
                        'config/targets.yaml).'),
        DeclareLaunchArgument('captures_out', default_value='calib_captures'),
        DeclareLaunchArgument('out_yaml', default_value=default_out_yaml),
        DeclareLaunchArgument('out_npz', default_value=default_out_npz),
        DeclareLaunchArgument('out_plots', default_value='calib_diagnostics'),
        DeclareLaunchArgument('camera_name', default_value='eval_camera'),
        DeclareLaunchArgument(
            'force', default_value='false',
            description='Pass --force to calib_solve (overwrite an existing camera_info.yaml '
                        '-- see README.md §4 "Calibrate once").'),
        DeclareLaunchArgument('allow_k3', default_value='false'),
        DeclareLaunchArgument('min_corners', default_value='8'),
        DeclareLaunchArgument('min_rot_deg', default_value='15.0'),
        DeclareLaunchArgument('min_trans_m', default_value='0.15'),
        DeclareLaunchArgument('sharpness_thresh', default_value='50.0'),
        DeclareLaunchArgument('max_frames', default_value='60'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument(
            'run_solve', default_value='true',
            description='If true (default), automatically run calib_solve against the capture '
                        'session calib_capture just wrote once it exits. false = capture only.'),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=_launch_setup)])
