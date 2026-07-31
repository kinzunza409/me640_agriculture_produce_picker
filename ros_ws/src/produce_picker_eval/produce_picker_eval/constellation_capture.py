"""
WP2 capture-side companion to calibrate_constellation.py (§5).

Live cube-face marker detection + capture, writing straight into the
detections JSON calibrate_constellation.py already expects (see its module
docstring -- this script is the "real producer" it names as a documented
handoff).

Mirrors calib_capture.py's UX and auto-accept discipline (sharpness /
pose-novelty / corner-count gating), but targets the CUBE's range_dictionary
markers instead of the calibration board. Manages the camera device itself
directly (same V4L2 lock/focus discipline as calib_capture.py, reused from
there) rather than depending on a separately-running usb_cam_node_exe --
this is a single `ros2 run` command, not a multi-terminal dance. The only
ROS involvement is a minimal node publishing a live debug image (marker
outlines + per-marker pose axes, reusing aruco_detector.draw_debug_image /
bgr_to_image_msg) to /eval/constellation_debug_image for `rqt_image_view` --
there is no subscriber, no other topic.

Requires an already-completed intrinsic calibration (--camera-info): this
script needs known K/dist to solve each frame's camera pose for the
pose-novelty accept gate and to draw debug axes. Run calib_capture.py +
calib_solve.py first if config/camera_info.npz does not exist yet.
"""

import argparse
import pathlib

import cv2
import numpy as np
from produce_picker_eval.aruco_detector import (
    bgr_to_image_msg,
    detect_markers,
    detector_parameters,
    draw_debug_image,
    marker_object_points,
    MarkerDebugInfo,
)
from produce_picker_eval.calib_capture import (
    is_novel_pose,
    lock_camera_controls,
    lock_focus,
    open_camera,
    sharpness_score,
)
from produce_picker_eval.calibrate_constellation import (
    init_camera_pose,
    nominal_face_corners,
    save_detections,
)
from produce_picker_eval.contracts import (
    default_config_path,
    load_camera_info,
    load_camera_info_npz,
    load_targets,
)
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Header


class DebugImagePublisher(Node):
    """Minimal node: publishes the live overlay for rqt_image_view. No subscriptions."""

    def __init__(
            self, topic='/eval/constellation_debug_image',
            frame_id='eval_camera_optical_frame'):
        super().__init__('constellation_capture')
        self._frame_id = frame_id
        self._pub = self.create_publisher(Image, topic, 1)

    def publish_bgr(self, bgr):
        """No-op unless something is actually subscribed -- drawing/encoding isn't free."""
        if self._pub.get_subscription_count() == 0:
            return
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self._frame_id
        self._pub.publish(bgr_to_image_msg(bgr, header))


def run_capture_session(
        cap, publisher, range_dict_name, cube_cfg, K, dist,
        min_corners=4, min_rot_deg=15.0, min_trans_m=0.10,
        sharpness_thresh=50.0, max_frames=400, headless=False):
    """
    Live auto-capture loop for constellation data.

    Mirrors calib_capture.run_capture_session's gating philosophy (sharpness
    + pose-novelty + corner-count, see that function's docstring) applied to
    whichever cube-face markers are visible in each frame, instead of a
    fixed board. A frame is accepted only if a camera pose can be solved
    against the nominal cube geometry (needs >=1 recognized face marker) and
    that pose is both sharp and sufficiently different from every previously
    accepted pose. `min_corners` defaults lower than calib_capture's (4, not
    8) since a single cube face is a valid, if less useful, accepted view --
    deliberately seek MULTI-face frames (see the module docstring and
    calibrate_constellation.py's coverage warnings) rather than relying on
    the gate alone, since the gate has no way to know two faces together is
    more valuable than one.

    Returns list of accepted per-frame dict[marker_id -> (4,2) image
    corners], ready for save_detections().
    """
    nominal_corners, face_by_id = nominal_face_corners(cube_cfg)
    detector_params = detector_parameters()
    marker_length = cube_cfg['marker_length_m']
    accepted_frames = []
    accepted_poses = []
    min_rot_rad = np.deg2rad(min_rot_deg)

    while len(accepted_frames) < max_frames:
        ok, frame = cap.read()
        if not ok:
            print('WARNING: frame grab failed, retrying')
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame

        found = detect_markers(gray, K, dist, range_dict_name, detector_params)
        cube_found = {mid: c for mid, c in found.items() if mid in nominal_corners}
        n_corners = len(cube_found) * 4

        debug_infos = []
        for marker_id, corners in cube_found.items():
            obj = marker_object_points(marker_length)
            solved, rvec, tvec = cv2.solvePnP(
                obj, corners, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            debug_infos.append(MarkerDebugInfo(
                dictionary_name=range_dict_name, marker_id=marker_id, corners=corners,
                marker_length_m=marker_length, rvec=rvec if solved else None,
                tvec=tvec if solved else None, reproj_error_px=None))

        status = 'searching'
        if n_corners >= min_corners:
            flat_corners = np.concatenate(list(cube_found.values()), axis=0).reshape(-1, 2)
            sharpness = sharpness_score(gray, flat_corners)
            try:
                rvec, tvec = init_camera_pose(cube_found, nominal_corners, K, dist)
                pose_ok = True
            except (ValueError, RuntimeError):
                pose_ok = False

            if not pose_ok:
                status = 'pose solve failed'
            elif sharpness < sharpness_thresh:
                status = f'blurred (sharpness={sharpness:.1f} < {sharpness_thresh})'
            elif not is_novel_pose(rvec, tvec, accepted_poses, min_rot_rad, min_trans_m):
                status = 'too similar to an accepted pose'
            else:
                accepted_frames.append(dict(cube_found))
                accepted_poses.append((rvec, tvec))
                faces_seen = sorted({face_by_id[mid] for mid in cube_found})
                status = f'ACCEPTED ({len(accepted_frames)}/{max_frames}) faces={faces_seen}'
        elif cube_found:
            status = f'only {len(cube_found)} markers ({n_corners} corners < {min_corners})'

        debug_img = draw_debug_image(gray, debug_infos, K, dist)
        cv2.putText(
            debug_img, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        cv2.putText(
            debug_img, f'accepted: {len(accepted_frames)}/{max_frames}', (10, 50),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        publisher.publish_bgr(debug_img)

        if not headless:
            try:
                cv2.imshow('constellation_capture', debug_img)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
            except cv2.error:
                print('WARNING: no display available, continuing headless')
                headless = True

    if not headless:
        cv2.destroyAllWindows()

    return accepted_frames


def _print_coverage_summary(accepted_frames, cube_cfg):
    """
    Print per-face and per-face-pair coverage.

    See calibrate_constellation.py's own matching diagnostic for why
    pairwise co-occurrence is what actually matters.
    """
    face_ids = cube_cfg['faces']
    observed_ids = {mid for frame in accepted_frames for mid in frame}
    print('Per-face frame counts:')
    for name, marker_id in sorted(face_ids.items()):
        count = sum(1 for f in accepted_frames if marker_id in f)
        print(f'  {name} (id {marker_id}): {count} frames')
        if count == 0:
            print(f'    WARNING: {name!r} was never detected -- move the cube so this face '
                  'is visible before running calibrate_constellation.py.')

    face_names = sorted(face_ids)
    for i, name_a in enumerate(face_names):
        for name_b in face_names[i + 1:]:
            id_a, id_b = face_ids[name_a], face_ids[name_b]
            co_count = sum(1 for f in accepted_frames if id_a in f and id_b in f)
            print(f'  {name_a}+{name_b} together: {co_count} frames')
            if co_count == 0 and id_a in observed_ids and id_b in observed_ids:
                print(f'    WARNING: {name_a!r}/{name_b!r} never appeared together -- their '
                      'relative geometry will not be directly constrained. Tilt the cube so '
                      'both faces are visible at once in some frames.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--device', required=True,
        help='camera device, e.g. /dev/v4l/by-id/usb-XXXX-video-index0 (never /dev/videoN, '
             'numbering is unstable across replug)')
    parser.add_argument('--width', type=int, default=1920)
    parser.add_argument('--height', type=int, default=1080)
    parser.add_argument('--fourcc', default='MJPG')
    parser.add_argument(
        '--out', type=pathlib.Path, default=pathlib.Path('constellation_detections.json'),
        help='output detections JSON (see calibrate_constellation.py module docstring for '
             'the schema) -- feed this into calibrate_constellation.py --detections')
    parser.add_argument(
        '--targets', type=pathlib.Path, default=None,
        help='path to targets.yaml (default: package config)')
    parser.add_argument(
        '--camera-info', type=pathlib.Path, required=True,
        help='WP1 camera_info .npz or .yaml -- REQUIRED, this script needs known intrinsics '
             'to solve per-frame camera poses (pose-novelty gate + debug axes). Run '
             'calib_capture.py + calib_solve.py first if this does not exist yet.')
    parser.add_argument(
        '--focus-absolute', type=int, default=None,
        help='v4l2 focus_absolute to lock -- should be the SAME value intrinsic calibration '
             'used (see the focus_absolute recorded in --camera-info, if it is an .npz). If '
             'omitted, whatever the camera is currently set to is used, unverified.')
    parser.add_argument(
        '--min-corners', type=int, default=4,
        help='minimum detected cube-marker corner points (4 per marker) before a frame is '
             'even considered -- default of 4 accepts single-face frames; see module '
             'docstring for why multi-face frames are still worth deliberately seeking')
    parser.add_argument('--min-rot-deg', type=float, default=15.0)
    parser.add_argument('--min-trans-m', type=float, default=0.10)
    parser.add_argument('--sharpness-thresh', type=float, default=50.0)
    parser.add_argument('--max-frames', type=int, default=400)
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args(argv)

    targets_path = args.targets or default_config_path('targets.yaml')
    cfg = load_targets(targets_path)
    cube_cfg = cfg['cube']
    range_dict_name = cfg['range_dictionary']

    if args.camera_info.suffix == '.npz':
        K, dist, _ = load_camera_info_npz(args.camera_info)
    else:
        K, dist, _ = load_camera_info(args.camera_info)

    print(
        "constellation_capture: bundle-adjustment data collection for the cube's real "
        f'face geometry ({sorted(cube_cfg["faces"])}).\n'
        'WHAT TO DO: move/rotate the cube by hand (or spin the robot in place, if already '
        'mounted) in front of this STATIONARY camera through many varied angles. Deliberately '
        'show face PAIRS together at oblique angles (front+left, front+top, left+top), not '
        'just one face straight-on at a time -- a face is only linked into the shared cube '
        'geometry through frames where it appears alongside another already-linked face. '
        'Move slowly and pause briefly at each pose -- frames auto-accept once sharp, '
        'sufficiently different from every already-accepted pose, and showing enough marker '
        'corners; there is no shutter button. Stop once the per-face and per-face-pair '
        'coverage printed at the end looks complete -- re-run if any WARNING appears.\n')

    print(f'Locking V4L2 controls on {args.device} ...')
    report = lock_camera_controls(args.device)
    for logical_name, entry in report.items():
        print(f'  {logical_name}: {entry}')
    if args.focus_absolute is not None:
        locked = lock_focus(args.device, args.focus_absolute)
        print(f'  focus: locked to focus_absolute={locked}')
    else:
        print('  focus: WARNING -- no --focus-absolute given, using whatever the camera is '
              'currently set to. This MUST match the focus intrinsic calibration used, or '
              'these detections will not be geometrically consistent with --camera-info.')

    cap = open_camera(args.device, args.width, args.height, args.fourcc)
    print(f'Opened {args.device} at {args.width}x{args.height} {args.fourcc}')

    rclpy.init(args=None)
    publisher = DebugImagePublisher()
    print(
        'Publishing live debug view (marker outlines + pose axes) to '
        '/eval/constellation_debug_image -- in another terminal, run:\n'
        '  ros2 run rqt_image_view rqt_image_view /eval/constellation_debug_image\n'
        '(a plain OpenCV preview window also opens locally unless --headless is passed)')

    try:
        accepted_frames = run_capture_session(
            cap, publisher, range_dict_name, cube_cfg, K, dist,
            min_corners=args.min_corners, min_rot_deg=args.min_rot_deg,
            min_trans_m=args.min_trans_m, sharpness_thresh=args.sharpness_thresh,
            max_frames=args.max_frames, headless=args.headless)
    finally:
        cap.release()
        publisher.destroy_node()
        rclpy.shutdown()

    save_detections(args.out, accepted_frames)
    print(f'\nAccepted {len(accepted_frames)} frames -> {args.out}')
    _print_coverage_summary(accepted_frames, cube_cfg)
    print(
        f'\nNext step: ros2 run produce_picker_eval calibrate_constellation '
        f'--detections {args.out} --camera-info {args.camera_info} '
        '(it will re-print any coverage warnings above and refuse nothing, but check them '
        'before trusting the result).')
    return args.out


if __name__ == '__main__':
    main()
