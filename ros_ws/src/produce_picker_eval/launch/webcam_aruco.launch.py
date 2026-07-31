"""
Launch driver + detector + ground-truth pose (§4.4 node graph).

`usb_cam_node_exe` -> `aruco_detector` -> `ground_truth_pose_node`. The
latter publishes BOTH `/eval/chassis_pose` and `/eval/ee_pose` (see its own
module docstring for why chassis and EE tracking share one node) --
whichever of the cube/EE tag is actually in frame. `eval.launch.py` wraps
this same graph and additionally starts optional `ros2 bag record`; it does
not add any extra pose-solving node, since there is only the one now.

All four eval-package nodes run **unnamespaced**: confirmed empirically this
session that `usb_cam_node_exe` publishes `/image_raw` + `/camera_info` (not
`/eval/camera/...` per the doc's §4.4 table -- that table names the intended
topics, but no remapping is actually applied anywhere in this package, so the
literal wire names are the bare `/image_raw` + `/camera_info` `usb_cam`
publishes by default) and `aruco_detector`/`ground_truth_pose_node` subscribe
`image_raw`/`camera_info` as *relative* names, which resolve directly against
those in the default namespace. No remaps are declared here for that reason.

--------------------------------------------------------------------------
CRITICAL BUG WORKED AROUND HERE: `usb_cam_node_exe` cannot open a
`/dev/v4l/by-id/...` symlink path directly -- passing one straight through as
the `video_device` parameter produced, this session:

    Device specified is not available: /dev/../../video2

i.e. `usb_cam` appears to do its own relative-path munging on the symlink
target rather than resolving the symlink first, and ends up with a garbage
path. Since §9 of docs/eval_package_prompt.md separately requires by-id paths
("`/dev/video*` numbering is unstable... always use `/dev/v4l/by-id/`"), the
fix belongs here, once, rather than as a workaround every operator has to
remember: `_resolve_video_device()` below calls `os.path.realpath()` on the
by-id path *at launch time* (inside an OpaqueFunction, so it runs when this
launch file is actually invoked, not at import time) and passes the resolved
real device node (e.g. `/dev/video2`) to `usb_cam`'s `video_device` param.
This keeps the by-id stability benefit (the operator-facing argument, and
what's recorded/typed, is always the stable by-id path) while sidestepping
usb_cam's inability to parse that path form itself.
--------------------------------------------------------------------------

OPERATOR WARNING -- also found this session, see README.md for the full
write-up: `usb_cam`'s own auto-lock parameters (`autofocus`, `autoexposure`,
`auto_white_balance` and their `focus`/`exposure`/`white_balance` value
params) do **not** reliably control this camera. `usb_cam` logs
`unknown control 'exposure_auto'`, `'exposure_absolute'`, `'focus_auto'`,
`'white_balance_temperature_auto'` -- it targets older UVC control names than
what this camera's V4L2 driver actually exposes (confirmed via
`v4l2-ctl --list-ctrls-menus` this session: this camera has
`auto_exposure`, `exposure_time_absolute`, `focus_automatic_continuous`,
`white_balance_automatic` instead). Setting usb_cam's params does not error --
it just silently fails to apply. **Lock exposure/white-balance with
`v4l2-ctl --set-ctrl=...` directly, and read back to confirm, BEFORE
launching this file** (exact commands in README.md). The params below are
still declared and still passed through (some camera/driver combinations do
honour them, and it's harmless to also set them), but do not trust them alone
on this camera.

FOCUS is handled differently from exposure/white-balance, automatically: see
`focus_absolute` below -- unlike those, a mismatched focus doesn't just look
slightly off, it silently invalidates the calibrated intrinsics entirely, so
this file re-locks it itself at launch time rather than relying on the
operator remembering a manual step (confirmed necessary this session:
`focus_automatic_continuous` was found reset back to *on* mid-session after a
USB replug, despite having been explicitly disabled earlier).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from produce_picker_eval.calib_capture import lock_focus
from produce_picker_eval.contracts import load_focus_absolute
import yaml

# Real by-id path found for the tripod webcam this session. Re-run
# `ls /dev/v4l/by-id/` if the camera/USB port changes -- by-id names encode
# the make/serial/interface, so they only change if the hardware does.
DEFAULT_VIDEO_DEVICE_BY_ID = (
    '/dev/v4l/by-id/usb-SunplusIT_Inc_Streaming_Webcam_JML20201021V1-video-index0'
)

# [x, y, z, qx, qy, qz, qw] identity -- matches ground_truth_pose_node.py's
# own ROS parameter defaults (§4.4). Kept as a YAML-parsable string so it
# round-trips cleanly as a single launch argument.
IDENTITY_POSE_YAML = '[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]'


def _parse_pose_arg(raw, name):
    """Parse a launch argument string into a [x,y,z,qx,qy,qz,qw] float list."""
    values = yaml.safe_load(raw)
    if not isinstance(values, list) or len(values) != 7:
        raise ValueError(
            f"launch argument '{name}' must be a 7-element [x,y,z,qx,qy,qz,qw] "
            f'list, got: {raw!r}')
    return [float(v) for v in values]


def _to_bool(raw):
    return str(raw).strip().lower() in ('true', '1', 'yes')


def _launch_setup(context, *args, **kwargs):
    video_device_by_id = LaunchConfiguration('video_device_by_id').perform(context)
    resolved_device = os.path.realpath(video_device_by_id)
    if not os.path.exists(resolved_device):
        # Don't silently launch against a dangling/nonexistent path -- fail
        # loudly with both the by-id path and what it resolved to, since a
        # bad resolution is exactly the "not available: /dev/../../video2"
        # failure mode this file exists to avoid.
        raise RuntimeError(
            f"video_device_by_id '{video_device_by_id}' resolved to "
            f"'{resolved_device}', which does not exist. Check "
            '`ls -l /dev/v4l/by-id/` -- the camera may be unplugged or the '
            'by-id name may have changed.')

    focus_absolute = int(LaunchConfiguration('focus_absolute').perform(context))
    if focus_absolute != -1:
        # Re-lock every launch, not just once -- see the module docstring's
        # FOCUS paragraph: this control has been observed to silently reset
        # itself across a USB replug, so trusting a stale prior lock is
        # exactly the failure mode this file exists to close. Raises
        # CalibCaptureError (a RuntimeError) if it doesn't verifiably stick,
        # matching this file's existing fail-loud style below.
        locked = lock_focus(resolved_device, focus_absolute)
        print(f'[webcam_aruco.launch.py] locked focus_absolute={locked} on {resolved_device}')
    else:
        print('[webcam_aruco.launch.py] focus_absolute=-1 (not touching focus) -- either no '
              'calibration has been run yet, or this is an intentional override; see '
              'README.md §4 if that is unexpected.')

    world_t_camera = _parse_pose_arg(
        LaunchConfiguration('world_t_camera').perform(context), 'world_t_camera')
    cube_t_base_link = _parse_pose_arg(
        LaunchConfiguration('cube_t_base_link').perform(context), 'cube_t_base_link')
    ee_tag_t_ee_frame = _parse_pose_arg(
        LaunchConfiguration('ee_tag_t_ee_frame').perform(context), 'ee_tag_t_ee_frame')

    usb_cam_node = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam_node_exe',
        output='screen',
        parameters=[{
            'video_device': resolved_device,
            'framerate': float(LaunchConfiguration('framerate').perform(context)),
            'io_method': 'mmap',
            'frame_id': 'eval_camera_optical_frame',
            'pixel_format': LaunchConfiguration('pixel_format').perform(context),
            'image_width': int(LaunchConfiguration('image_width').perform(context)),
            'image_height': int(LaunchConfiguration('image_height').perform(context)),
            'camera_name': 'eval_camera',
            'camera_info_url': LaunchConfiguration('camera_info_url').perform(context),
            # Manual camera-lock passthroughs -- see the OPERATOR WARNING in
            # this file's module docstring: do not trust these alone on this
            # camera model, use v4l2-ctl per README.md instead.
            'autofocus': _to_bool(LaunchConfiguration('autofocus').perform(context)),
            'focus': int(LaunchConfiguration('focus').perform(context)),
            'autoexposure': _to_bool(LaunchConfiguration('autoexposure').perform(context)),
            'exposure': int(LaunchConfiguration('exposure').perform(context)),
            'auto_white_balance': _to_bool(
                LaunchConfiguration('auto_white_balance').perform(context)),
            'white_balance': int(LaunchConfiguration('white_balance').perform(context)),
        }],
    )

    aruco_detector_node = Node(
        package='produce_picker_eval',
        executable='aruco_detector',
        name='aruco_detector',
        output='screen',
        parameters=[{
            'targets_yaml': LaunchConfiguration('targets_yaml').perform(context),
        }],
    )

    ground_truth_pose_node = Node(
        package='produce_picker_eval',
        executable='ground_truth_pose_node',
        name='ground_truth_pose_node',
        output='screen',
        parameters=[{
            'constellation_yaml': LaunchConfiguration('constellation_yaml').perform(context),
            'targets_yaml': LaunchConfiguration('targets_yaml').perform(context),
            'world_t_camera': world_t_camera,
            'cube_t_base_link': cube_t_base_link,
            'ee_tag_t_ee_frame': ee_tag_t_ee_frame,
        }],
    )

    # aruco_detector only computes/publishes /eval/debug_image while
    # something is subscribed to it (see its module docstring) -- so simply
    # launching this viewer, conditioned on debug_view, is what turns the
    # drawing on, no separate flag needed on aruco_detector's side.
    debug_view_node = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        name='eval_debug_view',
        output='screen',
        arguments=['/eval/debug_image'],
        condition=IfCondition(LaunchConfiguration('debug_view')),
    )

    return [usb_cam_node, aruco_detector_node, ground_truth_pose_node, debug_view_node]


def generate_launch_description():
    default_camera_info_url = 'file://' + os.path.join(
        get_package_share_directory('produce_picker_eval'), 'config', 'camera_info.yaml')
    default_camera_info_npz = os.path.join(
        get_package_share_directory('produce_picker_eval'), 'config', 'camera_info.npz')
    # -1 sentinel = "don't touch focus" -- either no calibration has been run
    # yet (camera_info.npz doesn't exist) or calib_capture.py was run without
    # --focus-absolute. A plain launch with no override therefore
    # automatically matches whatever focus intrinsic calibration was actually
    # done at, with zero operator action required.
    _default_focus = load_focus_absolute(default_camera_info_npz)
    default_focus_absolute = '-1' if _default_focus is None else str(_default_focus)

    declared_arguments = [
        DeclareLaunchArgument(
            'video_device_by_id',
            default_value=DEFAULT_VIDEO_DEVICE_BY_ID,
            description=(
                'Stable /dev/v4l/by-id/... path to the eval webcam. Resolved '
                'to its real /dev/videoN node at launch time via '
                'os.path.realpath() (see module docstring) -- usb_cam_node_exe '
                'cannot open the by-id symlink path directly.'),
        ),
        DeclareLaunchArgument(
            'image_width', default_value='1920',
            description='Must match the resolution used for intrinsic calibration exactly.'),
        DeclareLaunchArgument(
            'image_height', default_value='1080',
            description='Must match the resolution used for intrinsic calibration exactly.'),
        DeclareLaunchArgument(
            'framerate', default_value='30.0'),
        DeclareLaunchArgument(
            'pixel_format', default_value='mjpeg2rgb',
            description='Must match the mode used for intrinsic calibration (§9: MJPEG vs YUYV).'),
        DeclareLaunchArgument(
            'camera_info_url', default_value=default_camera_info_url,
            description=(
                'file:// URL to camera_info.yaml. NOT present until calib_solve.py '
                '(WP1) has been run on real hardware captures -- see README.md. '
                'Do not fabricate a placeholder calibration.'),
        ),
        DeclareLaunchArgument(
            'targets_yaml', default_value='',
            description=(
                "Pass-through to aruco_detector/ground_truth_pose_node ('' = "
                'installed config/targets.yaml).')),
        DeclareLaunchArgument(
            'constellation_yaml', default_value='',
            description=(
                "Pass-through to ground_truth_pose_node ('' = installed "
                'config/constellation.yaml). That file does NOT exist until '
                'calibrate_constellation.py (WP2) has been run on real hardware '
                'captures -- see README.md.'),
        ),
        DeclareLaunchArgument(
            'world_t_camera', default_value=IDENTITY_POSE_YAML,
            description=(
                '[x,y,z,qx,qy,qz,qw] stationary-camera-in-world extrinsic, passed '
                'to ground_truth_pose_node (used for both the chassis and EE '
                'branches, since it is physically the same camera-in-world '
                'extrinsic either way). Identity is a placeholder pending the '
                'floor-tag/world calibration (§2); see README.md.'),
        ),
        DeclareLaunchArgument(
            'cube_t_base_link', default_value=IDENTITY_POSE_YAML,
            description=(
                '[x,y,z,qx,qy,qz,qw] cube-mount-offset extrinsic, passed to '
                'ground_truth_pose_node. Identity is a placeholder pending that '
                'calibration; see README.md.'),
        ),
        DeclareLaunchArgument(
            'ee_tag_t_ee_frame', default_value=IDENTITY_POSE_YAML,
            description=(
                '[x,y,z,qx,qy,qz,qw] EE-tag-to-EE-frame mounting offset, passed '
                'to ground_truth_pose_node. Identity is a placeholder pending '
                'that calibration; see README.md.'),
        ),
        # --- Manual camera-lock args. See the OPERATOR WARNING in this
        # file's module docstring: on this camera these usb_cam params
        # silently fail to apply. Lock via v4l2-ctl first (README.md); these
        # remain declared/passed-through as a harmless no-op / best-effort on
        # cameras where they DO work. -1 means "don't touch this param".
        DeclareLaunchArgument('autofocus', default_value='false'),
        DeclareLaunchArgument(
            'focus', default_value='-1',
            description=(
                '-1 = leave alone. The operator must already have locked focus '
                'via v4l2-ctl and verified read-back -- see README.md.')),
        DeclareLaunchArgument('autoexposure', default_value='false'),
        DeclareLaunchArgument(
            'exposure', default_value='-1',
            description='-1 = leave alone; lock via v4l2-ctl first, see README.md.'),
        DeclareLaunchArgument('auto_white_balance', default_value='false'),
        DeclareLaunchArgument(
            'white_balance', default_value='-1',
            description='-1 = leave alone; lock via v4l2-ctl first, see README.md.'),
        # --- focus_absolute: NOT part of the manual-lock group above. Unlike
        # exposure/white-balance, this is actively enforced by this launch
        # file itself (see _launch_setup and the module docstring's FOCUS
        # paragraph) via the same v4l2-ctl-backed lock_focus() calib_capture.py
        # uses, not just passed through to usb_cam's unreliable `focus` param.
        DeclareLaunchArgument(
            'focus_absolute', default_value=default_focus_absolute,
            description=(
                '-1 = do not touch focus (no calibration run yet, or an intentional '
                'override). Any other value: before starting usb_cam_node, disable '
                'continuous autofocus and set+verify focus_absolute to exactly this '
                'value via v4l2-ctl. Defaults to whatever focus_absolute '
                'calib_capture.py locked during intrinsic calibration (read from '
                'config/camera_info.npz), so a plain launch with no override '
                'automatically matches calibration -- pass this explicitly only to '
                'deliberately override that.')),
        DeclareLaunchArgument(
            'debug_view', default_value='false',
            description=(
                'If true, open a live rqt_image_view window on /eval/debug_image '
                '(marker outlines, IDs, per-marker reprojection error, and pose '
                'axes where a size is known). Requires a display (X11/Wayland '
                'forwarding) to actually show a window -- this only starts the '
                'viewer node, it cannot conjure a display that is not there.'),
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=_launch_setup)])
