"""
WP1 (§5): interactive ArUco grid-board calibration capture.

Deliberately split from calib_solve.py: re-solving is common and
re-capturing each time is unacceptable, so this module's only job is to
produce a clean set of lossless images + cached corner detections on disk.

The calibration board (docs/calibration_charuco.jpeg) is a planar ArUco
GRID ARRAY, not a ChArUco board -- confirmed from the photo: every cell
holds a full marker, small black squares only at grid-line intersections
(print registration marks, not chessboard corners). See calib_solve.py's
module docstring for the full rationale; this module just detects markers
(cv2.aruco.detectMarkers) and solves per-frame board pose via solvePnP over
every matched marker corner -- no ChArUco interpolation, no
cv2.aruco.Board/GridBoard object.

Per §5 WP1, the highest-value features here are the ones that stop a bad
session from looking fine until calib_solve.py is run hours later:
- V4L2 controls are set then **read back and asserted**, since a control
  that silently fails to stick is the single most common way to waste a
  session.
- A coverage tracker grid shows which image regions have actually yielded
  corners -- the classic failure is 40 views clustered in the centre, which
  gives a fine RMS and garbage distortion coefficients.
- Auto-capture requires corner count, pose novelty, AND sharpness together,
  so accepted frames carry real information instead of near-duplicates.
"""

import argparse
import datetime
import pathlib
import re
import subprocess

import cv2
import numpy as np

from produce_picker_eval.calib_solve import board_object_points
from produce_picker_eval.contracts import default_config_path, load_targets

# Logical control -> ordered list of (candidate v4l2-ctl name, locked value)
# to try. UVC control naming varies across drivers/kernels, so each logical
# control is tried under multiple known names; the first one present on the
# device wins. `locked value` is the value meaning "off"/"manual" for a
# plain boolean control -- IGNORED for a control that turns out to be
# menu-typed on the actual device, even if it looks boolean by name: e.g.
# `auto_exposure` is a plain bool on some cameras but a menu (1=Manual,
# 3=Aperture Priority, no 0 at all) on this project's real camera, so
# lock_camera_controls() always resolves menu-typed controls dynamically via
# _resolve_menu_locked_value regardless of what's written here.
CONTROL_CANDIDATES = {
    'autofocus': [('focus_automatic_continuous', 0), ('focus_auto', 0)],
    'auto_exposure': [('auto_exposure', 0), ('exposure_auto', None)],
    'auto_white_balance': [
        ('white_balance_automatic', 0), ('white_balance_temperature_auto', 0)],
    'stabilization': [('image_stabilization', 0), ('pan_speed', 0)],
}


class CalibCaptureError(RuntimeError):
    """A V4L2 control failed to lock, or the camera could not be opened."""


# ---------------------------------------------------------------------------
# V4L2 control locking -- shells out to v4l2-ctl so "set" and "read back"
# are two independently-verifiable steps, per §5 WP1.
# ---------------------------------------------------------------------------

def list_v4l2_controls(device):
    """
    Parse `v4l2-ctl --list-ctrls-menus` into name -> control-info dict.

    Each entry has keys: type ('int'|'bool'|'menu'), min, max, default,
    value, and (menu controls only) items: dict[int, str].
    """
    out = subprocess.run(
        ['v4l2-ctl', '-d', str(device), '--list-ctrls-menus'],
        capture_output=True, text=True, check=True).stdout

    controls = {}
    current = None
    header_re = re.compile(
        r'^\s*(\w+)\s+0x[0-9a-fA-F]+\s+\((\w+)\)\s*:\s*(.*)$')
    item_re = re.compile(r'^\s*(\d+):\s*(.*)$')
    for line in out.splitlines():
        header = header_re.match(line)
        if header:
            name, ctype, rest = header.groups()
            info = {'type': ctype}
            for key in ('min', 'max', 'default', 'value'):
                m = re.search(rf'{key}=(-?\d+)', rest)
                if m:
                    info[key] = int(m.group(1))
            if ctype == 'menu':
                info['items'] = {}
            controls[name] = info
            current = name if ctype == 'menu' else None
            continue
        if current is not None:
            item = item_re.match(line)
            if item:
                controls[current]['items'][int(item.group(1))] = item.group(2).strip()
    return controls


def get_v4l2_control(device, name):
    """Read one control's current value back from the device, or None if absent."""
    result = subprocess.run(
        ['v4l2-ctl', '-d', str(device), f'--get-ctrl={name}'],
        capture_output=True, text=True)
    if result.returncode != 0:
        return None
    m = re.search(r':\s*(-?\d+)', result.stdout)
    return int(m.group(1)) if m else None


def set_v4l2_control(device, name, value):
    """Write one control. Returns True iff v4l2-ctl reported success."""
    result = subprocess.run(
        ['v4l2-ctl', '-d', str(device), f'--set-ctrl={name}={value}'],
        capture_output=True, text=True)
    return result.returncode == 0


def _resolve_menu_locked_value(info):
    """Pick the "manual"/"off" menu index for a menu-typed control, if any."""
    for idx, label in info.get('items', {}).items():
        if 'manual' in label.lower():
            return idx
    return None


def lock_focus(device, focus_absolute):
    """
    Disable continuous autofocus and set a specific manual focus value.

    Separate from lock_camera_controls() because a locked focus value is
    load-bearing for calibration validity in a way autofocus/exposure/white
    balance aren't -- re-asserted every call rather than trusting a previous
    manual v4l2-ctl invocation, since focus_automatic_continuous has been
    observed (this project, live debugging session) to silently reset itself
    back on across a USB replug/reconnect, silently invalidating a "locked"
    focus. Raises CalibCaptureError if either write doesn't verifiably stick.
    Returns the verified focus_absolute readback.
    """
    ok = set_v4l2_control(device, 'focus_automatic_continuous', 0)
    readback = get_v4l2_control(device, 'focus_automatic_continuous')
    if not ok or readback != 0:
        raise CalibCaptureError(
            f'could not disable focus_automatic_continuous on {device} '
            f'(readback={readback}) -- refusing to trust a manual focus value '
            'while autofocus might still be active')

    ok = set_v4l2_control(device, 'focus_absolute', focus_absolute)
    readback = get_v4l2_control(device, 'focus_absolute')
    if not ok or readback != focus_absolute:
        raise CalibCaptureError(
            f'focus_absolute did not stick on {device}: requested '
            f'{focus_absolute}, read back {readback}')
    return readback


def lock_camera_controls(device, logical_controls=None):
    """
    Lock autofocus/auto-exposure/auto-white-balance/stabilisation off.

    Sets each present control then reads it back and raises
    CalibCaptureError if the readback disagrees with what was requested --
    that mismatch is exactly the "silent control failure" §5 WP1 warns
    about. A control that is simply absent from this device is not an
    error (not every webcam exposes every knob) but is reported as such so
    it isn't mistaken for "locked".

    Returns dict[logical_name -> {'control': str or None, 'requested':
    int or None, 'readback': int or None, 'locked': bool}].
    """
    logical_controls = logical_controls or CONTROL_CANDIDATES
    available = list_v4l2_controls(device)
    report = {}

    for logical_name, candidates in logical_controls.items():
        entry = {'control': None, 'requested': None, 'readback': None, 'locked': False}
        for name, locked_value in candidates:
            info = available.get(name)
            if info is None:
                continue
            if info.get('type') == 'menu':
                # Always resolve menu-typed controls by label, even when the
                # candidate has a hardcoded guess -- confirmed necessary on
                # real hardware: this camera's own 'auto_exposure' is itself
                # a menu (1=Manual, 3=Aperture Priority, no 0 at all), so a
                # hardcoded locked_value=0 guess fails every time despite
                # looking like a normal boolean "off" control.
                locked_value = _resolve_menu_locked_value(info)
            if locked_value is None:
                continue

            ok = set_v4l2_control(device, name, locked_value)
            readback = get_v4l2_control(device, name)
            entry.update(control=name, requested=locked_value, readback=readback)
            if ok and readback == locked_value:
                entry['locked'] = True
            else:
                raise CalibCaptureError(
                    f'control "{name}" (logical "{logical_name}") did not stick: '
                    f'requested {locked_value}, read back {readback} -- '
                    'aborting rather than capturing with an unverified control state')
            break
        report[logical_name] = entry
        if entry['control'] is None:
            print(f'WARNING: no known control found for "{logical_name}" on {device} '
                  '-- this device may not support locking it.')

    return report


# ---------------------------------------------------------------------------
# Camera open + fixed resolution/pixel format (§5 WP1: intrinsics are
# resolution-specific; rescaling fx,fy,cx,cy after the fact is not valid).
# ---------------------------------------------------------------------------

def open_camera(device, width, height, fourcc='MJPG'):
    """
    Open `device` and fix resolution + pixel format, asserting they stuck.

    Returns the opened cv2.VideoCapture. Raises CalibCaptureError if the
    device won't open or the requested mode does not take.
    """
    cap = cv2.VideoCapture(str(device), cv2.CAP_V4L2)
    if not cap.isOpened():
        raise CalibCaptureError(f'could not open camera at {device}')

    fourcc_code = cv2.VideoWriter_fourcc(*fourcc)
    cap.set(cv2.CAP_PROP_FOURCC, fourcc_code)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    if (actual_w, actual_h) != (width, height):
        cap.release()
        raise CalibCaptureError(
            f'requested {width}x{height} but device reports {actual_w}x{actual_h} -- '
            'refusing to capture at an unconfirmed resolution')
    if actual_fourcc != fourcc_code:
        got = _fourcc_to_str(actual_fourcc)
        cap.release()
        raise CalibCaptureError(
            f'requested pixel format {fourcc} but device reports {got}')

    return cap


def _fourcc_to_str(code):
    return ''.join(chr((code >> (8 * i)) & 0xFF) for i in range(4))


# ---------------------------------------------------------------------------
# Coverage tracker: which image regions have yielded corners so far.
# ---------------------------------------------------------------------------

class CoverageGrid:
    """
    Track which cells of an (rows x cols) image grid have yielded a corner.

    §5 WP1: this is the highest-value feature in the capture script -- the
    classic failure mode is 40 views clustered in the centre, which biases
    the distortion coefficients exactly where the robot will often be, at
    the image periphery.
    """

    def __init__(self, image_size, rows=6, cols=8):
        self.width, self.height = image_size
        self.rows = rows
        self.cols = cols
        self.counts = np.zeros((rows, cols), dtype=int)

    def update(self, corners_img):
        corners_img = np.asarray(corners_img).reshape(-1, 2)
        cols_idx = np.clip(
            (corners_img[:, 0] / self.width * self.cols).astype(int), 0, self.cols - 1)
        rows_idx = np.clip(
            (corners_img[:, 1] / self.height * self.rows).astype(int), 0, self.rows - 1)
        for r, c in zip(rows_idx, cols_idx):
            self.counts[r, c] += 1

    def coverage_fraction(self):
        """Fraction of grid cells that have seen at least one corner."""
        return float(np.count_nonzero(self.counts)) / self.counts.size

    def render_overlay(self, img):
        """Draw the coverage grid onto a BGR copy of img, green=seen, red=empty."""
        vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR) if img.ndim == 2 else img.copy()
        cell_w = self.width / self.cols
        cell_h = self.height / self.rows
        for r in range(self.rows):
            for c in range(self.cols):
                x0, y0 = int(c * cell_w), int(r * cell_h)
                x1, y1 = int((c + 1) * cell_w), int((r + 1) * cell_h)
                seen = self.counts[r, c] > 0
                color = (0, 180, 0) if seen else (0, 0, 200)
                cv2.rectangle(vis, (x0, y0), (x1, y1), color, 1)
        return vis


# ---------------------------------------------------------------------------
# Auto-capture gating: corner count, pose novelty, sharpness (§5 WP1).
# ---------------------------------------------------------------------------

def sharpness_score(gray, corners_img, margin_px=20):
    """
    Variance-of-Laplacian over the board's bounding-box ROI (+ margin).

    Low variance ⇒ blurred/defocused/motion-blurred frame; used to reject
    those before they ever reach the accepted set.
    """
    corners_img = np.asarray(corners_img).reshape(-1, 2)
    x0 = max(0, int(corners_img[:, 0].min()) - margin_px)
    y0 = max(0, int(corners_img[:, 1].min()) - margin_px)
    x1 = min(gray.shape[1], int(corners_img[:, 0].max()) + margin_px)
    y1 = min(gray.shape[0], int(corners_img[:, 1].max()) + margin_px)
    roi = gray[y0:y1, x0:x1]
    if roi.size == 0:
        return 0.0
    return float(cv2.Laplacian(roi, cv2.CV_64F).var())


def pose_distance(rvec_a, tvec_a, rvec_b, tvec_b):
    """Return (rotation_diff_rad, translation_diff_m) between two board poses."""
    R_a, _ = cv2.Rodrigues(np.asarray(rvec_a).reshape(3, 1))
    R_b, _ = cv2.Rodrigues(np.asarray(rvec_b).reshape(3, 1))
    R_diff = R_a.T @ R_b
    cos_angle = np.clip((np.trace(R_diff) - 1.0) / 2.0, -1.0, 1.0)
    rot_diff = float(np.arccos(cos_angle))
    t_a = np.asarray(tvec_a).reshape(3)
    t_b = np.asarray(tvec_b).reshape(3)
    trans_diff = float(np.linalg.norm(t_b - t_a))
    return rot_diff, trans_diff


def is_novel_pose(rvec, tvec, accepted_poses, min_rot_rad, min_trans_m):
    """
    Reject (rvec, tvec) if it is a near-duplicate of any accepted pose.

    §5 WP1: reject frames close to an already-accepted pose -- near-identical
    views constrain nothing, and tilt diversity carries the calibration
    information. "Close" means close in both rotation AND translation
    simultaneously to the same accepted view.
    """
    for accepted_rvec, accepted_tvec in accepted_poses:
        rot_diff, trans_diff = pose_distance(accepted_rvec, accepted_tvec, rvec, tvec)
        if rot_diff < min_rot_rad and trans_diff < min_trans_m:
            return False
    return True


def solve_board_pose(marker_corners, marker_ids, obj_by_id, K, dist):
    """
    Estimate the board pose via solvePnP over every matched marker.

    Pools every detected marker whose id is part of the board into one
    solvePnP call; unrecognized ids (e.g. a stray range-dictionary marker
    in frame) are silently ignored.
    """
    obj_pts, img_pts = [], []
    for corners, marker_id in zip(marker_corners, marker_ids.reshape(-1)):
        obj = obj_by_id.get(int(marker_id))
        if obj is None:
            continue
        obj_pts.append(obj)
        img_pts.append(corners.reshape(4, 2))
    if not obj_pts:
        return None, None
    obj_pts = np.concatenate(obj_pts, axis=0).astype(np.float32)
    img_pts = np.concatenate(img_pts, axis=0).astype(np.float32)
    ok, rvec, tvec = cv2.solvePnP(
        obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    return (rvec, tvec) if ok else (None, None)


# ---------------------------------------------------------------------------
# Capture loop.
# ---------------------------------------------------------------------------

def detect_board_markers(gray, dictionary, detector_params):
    """Run legacy detectMarkers against the calibration board's dictionary."""
    marker_corners, marker_ids, _ = cv2.aruco.detectMarkers(
        gray, dictionary, parameters=detector_params)
    return marker_corners, marker_ids


def save_capture(
        out_dir, index, gray, marker_corners, marker_ids, image_size, focus_absolute=None):
    """Save a lossless PNG + cached marker corner arrays for one accepted frame."""
    out_dir = pathlib.Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = f'capture_{index:04d}'
    png_path = out_dir / f'{stem}.png'
    npz_path = out_dir / f'{stem}.npz'
    # PNG is lossless by construction; explicit zero compression tradeoff
    # (max compression, still lossless) is left to cv2 defaults.
    cv2.imwrite(str(png_path), gray)
    corners_arr = np.concatenate(marker_corners, axis=0).reshape(-1, 4, 2).astype(np.float32)
    npz_fields = {
        'marker_corners': corners_arr,
        'marker_ids': np.asarray(marker_ids).reshape(-1).astype(np.int32),
        'image_size': np.array(image_size, dtype=int)}
    if focus_absolute is not None:
        npz_fields['focus_absolute'] = np.array(int(focus_absolute))
    np.savez(npz_path, **npz_fields)
    return png_path, npz_path


def run_capture_session(
        cap, dictionary, obj_by_id, K_guess, dist_guess, out_dir,
        min_corners=8, min_rot_deg=15.0, min_trans_m=0.15,
        sharpness_thresh=50.0, coverage_rows=6, coverage_cols=8,
        max_frames=60, headless=False, focus_absolute=None):
    """
    Run the live auto-capture loop until max_frames accepted or 'q' pressed.

    K_guess/dist_guess are only used to estimate a per-frame board pose for
    the novelty gate -- they do not need to be accurate calibration output,
    a rough guess (e.g. from EXIF/nominal FOV) is enough since novelty only
    needs relative pose differences between frames of the same session.
    `min_corners` counts detected-marker corner points (4 per marker), not
    ChArUco interpolated corners.

    Returns the CoverageGrid and the list of (png_path, npz_path) accepted.
    """
    detector_params = cv2.aruco.DetectorParameters_create()
    # The calibration board is AprilTag 36h11 (see targets.yaml's board_dictionary
    # note), which needs a 2-cell border, not ArUco's 1-cell default -- confirmed
    # empirically, detection silently finds zero markers at the default of 1.
    detector_params.markerBorderBits = 2
    image_size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    coverage = CoverageGrid(image_size, rows=coverage_rows, cols=coverage_cols)
    accepted_poses = []
    accepted_paths = []
    min_rot_rad = np.deg2rad(min_rot_deg)
    index = 0

    while len(accepted_paths) < max_frames:
        ok, frame = cap.read()
        if not ok:
            print('WARNING: frame grab failed, retrying')
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame

        marker_corners, marker_ids = detect_board_markers(gray, dictionary, detector_params)
        n_markers = 0 if marker_ids is None else len(marker_ids)
        n_corners = n_markers * 4

        status = 'searching'
        if n_corners >= min_corners:
            flat_corners = np.concatenate(marker_corners, axis=0).reshape(-1, 2)
            sharpness = sharpness_score(gray, flat_corners)
            rvec, tvec = solve_board_pose(
                marker_corners, marker_ids, obj_by_id, K_guess, dist_guess)
            novel = (
                rvec is not None
                and is_novel_pose(rvec, tvec, accepted_poses, min_rot_rad, min_trans_m))

            if rvec is None:
                status = 'pose solve failed'
            elif sharpness < sharpness_thresh:
                status = f'blurred (sharpness={sharpness:.1f} < {sharpness_thresh})'
            elif not novel:
                status = 'too similar to an accepted pose'
            else:
                png_path, npz_path = save_capture(
                    out_dir, index, gray, marker_corners, marker_ids, image_size,
                    focus_absolute=focus_absolute)
                coverage.update(flat_corners)
                accepted_poses.append((rvec, tvec))
                accepted_paths.append((png_path, npz_path))
                index += 1
                status = f'ACCEPTED ({len(accepted_paths)}/{max_frames})'
        elif n_markers > 0:
            status = f'only {n_markers} markers ({n_corners} corners < {min_corners})'

        if not headless:
            vis = coverage.render_overlay(gray)
            if marker_corners:
                cv2.aruco.drawDetectedMarkers(vis, marker_corners, marker_ids)
            cv2.putText(
                vis, f'{status} | coverage={coverage.coverage_fraction():.0%}',
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            # Always-visible, unlike `status` above -- that only shows
            # "ACCEPTED (N/max)" for the single frame it happens on, then
            # reverts to "searching"/"blurred"/etc. and the count vanishes.
            cv2.putText(
                vis, f'accepted: {len(accepted_paths)}/{max_frames}',
                (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
            try:
                cv2.imshow('calib_capture', vis)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
            except cv2.error:
                print('WARNING: no display available, continuing headless')
                headless = True

    if not headless:
        cv2.destroyAllWindows()

    return coverage, accepted_paths


# ---------------------------------------------------------------------------
# CLI.
# ---------------------------------------------------------------------------

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--device', required=True,
        help='camera device, e.g. /dev/v4l/by-id/usb-XXXX-video-index0 (never /dev/videoN, '
             'numbering is unstable across replug)')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--fourcc', default='MJPG')
    parser.add_argument('--out', type=pathlib.Path, default=pathlib.Path('calib_captures'))
    parser.add_argument(
        '--targets', type=pathlib.Path, default=None,
        help='path to targets.yaml (default: package config)')
    parser.add_argument(
        '--min-corners', type=int, default=8,
        help='minimum detected board-marker corner points (4 per marker) before a frame '
             'is even considered')
    parser.add_argument('--min-rot-deg', type=float, default=15.0)
    parser.add_argument('--min-trans-m', type=float, default=0.15)
    parser.add_argument('--sharpness-thresh', type=float, default=50.0)
    parser.add_argument('--max-frames', type=int, default=60)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument(
        '--focus-absolute', type=int, default=None,
        help='v4l2 focus_absolute value to lock (disables continuous autofocus first, then '
             'sets and verifies this exact value -- see README.md §1 step 3 for how to find '
             'a good value by eye). Strongly recommended: without it, whatever focus the '
             'camera happens to already be at is used, unverified, and this value is not '
             'recorded, so webcam_aruco.launch.py/eval.launch.py cannot automatically match '
             'it later. If given, this value is saved into every captured frame and threaded '
             'through calib_solve.py into camera_info.npz.')
    args = parser.parse_args(argv)

    targets_path = args.targets or default_config_path('targets.yaml')
    cfg = load_targets(targets_path)
    board_cfg = cfg['calibration_board']
    dictionary = cv2.aruco.Dictionary_get(getattr(cv2.aruco, cfg['board_dictionary']))
    obj_by_id = board_object_points(board_cfg)

    print(f'Locking V4L2 controls on {args.device} ...')
    report = lock_camera_controls(args.device)
    for logical_name, entry in report.items():
        print(f'  {logical_name}: {entry}')

    if args.focus_absolute is not None:
        locked = lock_focus(args.device, args.focus_absolute)
        print(f'  focus: locked to focus_absolute={locked}')
    else:
        print('  focus: WARNING -- no --focus-absolute given, using whatever the camera is '
              'currently set to, unverified and unrecorded')

    cap = open_camera(args.device, args.width, args.height, args.fourcc)
    print(f'Opened {args.device} at {args.width}x{args.height} {args.fourcc}')

    # Rough intrinsics guess for the novelty-gate pose solve only -- not
    # calibration output. Assumes a plausible FOV; refined values come from
    # calib_solve.py.
    fx = fy = 0.9 * max(args.width, args.height)
    K_guess = np.array([
        [fx, 0, args.width / 2.0], [0, fy, args.height / 2.0], [0, 0, 1.0]])
    dist_guess = np.zeros(5)

    out_dir = args.out / datetime.datetime.now().strftime('%Y%m%dT%H%M%S')
    coverage, accepted = run_capture_session(
        cap, dictionary, obj_by_id, K_guess, dist_guess, out_dir,
        min_corners=args.min_corners, min_rot_deg=args.min_rot_deg,
        min_trans_m=args.min_trans_m, sharpness_thresh=args.sharpness_thresh,
        max_frames=args.max_frames, headless=args.headless,
        focus_absolute=args.focus_absolute)

    cap.release()
    print(f'Accepted {len(accepted)} frames -> {out_dir}')
    print(f'Final coverage: {coverage.coverage_fraction():.0%} of grid cells hit')
    if args.focus_absolute is not None:
        print(f'Recorded focus_absolute={args.focus_absolute} in every capture -- '
              'calib_solve.py will carry it through to camera_info.npz.')
    return out_dir


if __name__ == '__main__':
    main()
