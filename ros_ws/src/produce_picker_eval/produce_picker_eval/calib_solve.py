"""
WP1 (§5): solve intrinsic calibration from captured ArUco grid-board corners.

Deliberately split from calib_capture.py: re-solving is common and
re-capturing each time is unacceptable. This module only reads cached
detections off disk -- it never touches a camera.

The calibration board (docs/calibration_charuco.jpeg) is a planar ArUco
GRID ARRAY, not a ChArUco board -- confirmed from the photo: every cell
holds a full marker, with small black squares only at grid-line
intersections (print registration marks, not chessboard corners). Same
"markers_x * markers_y individual markers on one shared backing" design as
the EE tag (see aruco_detector.ee_grid_object_points), just with its own
dictionary (board_dictionary) and its own targets.yaml block
(calibration_board). This module therefore calibrates with plain
`cv2.calibrateCameraExtended`, fed per-marker-corner object/image point
correspondences directly -- there is no cv2.aruco.Board/GridBoard object
involved anywhere in this pipeline.

Uses the *Extended variant specifically (not plain `calibrateCamera`)
because it is what returns per-view reprojection errors and parameter
standard deviations -- the diagnostics this module exists to produce are
the deliverable, not just the K/dist numbers. Per §5 WP1: overall RMS
< 0.3 px is healthy, > 2.0 px means stop and diagnose rather than proceed
(raised from the original 1.0 px on 2026-07-31 -- see
docs/calibration_handoff.md for why).
"""

import argparse
import pathlib

import cv2
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from produce_picker_eval.contracts import (  # noqa: E402
    default_config_path,
    load_targets,
    save_camera_info,
)

# stdDeviationsIntrinsics order per the OpenCV docstring, truncated to the
# 5-parameter plumb_bob model this module defaults to (fx,fy,cx,cy,k1,k2,
# p1,p2,k3). Extra rational/thin-prism slots are ignored if dist has fewer.
_INTRINSIC_PARAM_NAMES = ['fx', 'fy', 'cx', 'cy', 'k1', 'k2', 'p1', 'p2', 'k3']

# RMS thresholds from §5 WP1 diagnostics guidance. RMS_STOP_PX raised from
# 1.0 to 2.0 on 2026-07-31 (user decision, after the corner-order fix still
# left real capture sessions in the 1.5-7px range -- see
# docs/calibration_handoff.md for the full before/after numbers).
RMS_GOOD_PX = 0.3
RMS_STOP_PX = 2.0


class CalibSolveError(RuntimeError):
    """Captured corner data is missing, malformed, or fails to calibrate."""


def board_object_points(board_cfg):
    """
    Build dict[marker_id -> (4,3) object points] for the grid-array board.

    board_cfg is targets.yaml's `calibration_board` block. COLUMN-major
    (col 0 = left, row 0 = top within each column) starting at
    first_marker_id -- confirmed by direct decode + per-marker pixel
    centroid check against docs/calibration_charuco.jpeg and
    docs/calibration_board_close.jpeg (ids 0-5 fill the first column
    top-to-bottom, ids 6-11 the second column, etc; NOT row-major, that was
    an earlier, wrong assumption). Object points are centred on the whole
    array's geometric centre, z=0, corners ordered (0=BL, 1=TL, 2=TR, 3=BR).

    That corner order is NOT the (0=TL,1=TR,2=BR,3=BL) winding documented
    for aruco_detector.ee_grid_object_points -- confirmed wrong for this
    board by direct inspection of cv2.aruco.detectMarkers' real output
    (2026-07-31 calib fix session): across all 60 frames / 643 markers of
    ros_ws/calib_captures/20260731T172511/, corners[0]->corners[1] moves up
    (dy<0, 100% of markers) and corners[1]->corners[2] moves right (dx>0,
    100% of markers) -- i.e. detectMarkers starts at the bottom-left corner
    for this board, not the top-left. This was previously assumed to match
    ee_grid_object_points's TL-start convention and was the actual root
    cause of the garbage 2026-07-31 intrinsic calibration (see
    docs/calibration_handoff.md). The two boards use different marker
    dictionaries/detector settings (this board is DICT_APRILTAG_36h11 with
    markerBorderBits=2; the EE grid is a different dictionary at default
    border bits) and were never confirmed to share a corner convention --
    they don't. Kept as an independent copy here (not imported) so
    calib_solve/calib_capture don't pull in the rclpy-carrying
    aruco_detector module.
    """
    markers_x = board_cfg['markers_x']
    markers_y = board_cfg['markers_y']
    length = board_cfg['marker_length_m']
    sep = board_cfg['marker_separation_m']
    first_id = board_cfg['first_marker_id']
    half = length / 2.0
    pitch = length + sep
    width = markers_x * length + (markers_x - 1) * sep
    height = markers_y * length + (markers_y - 1) * sep

    points = {}
    for row in range(markers_y):
        cy = height / 2.0 - half - row * pitch
        for col in range(markers_x):
            cx = -width / 2.0 + half + col * pitch
            marker_id = first_id + col * markers_y + row
            points[marker_id] = np.array([
                [cx - half, cy - half, 0.0],  # 0 = BL
                [cx - half, cy + half, 0.0],  # 1 = TL
                [cx + half, cy + half, 0.0],  # 2 = TR
                [cx + half, cy - half, 0.0],  # 3 = BR
            ])
    return points


def load_captures(capture_dir):
    """
    Load cached marker corners saved by calib_capture.py.

    Returns (frames, image_size, focus_absolute): frames is a list of
    (marker_corners, marker_ids) tuples, one per view -- marker_corners
    (M,4,2) float32, marker_ids (M,) int32. image_size is (width, height),
    asserted identical across every cached view (§5 WP1: resolution is fixed
    at capture time, never rescaled after the fact). focus_absolute is the
    v4l2 value calib_capture.py's --focus-absolute locked, likewise asserted
    identical across every view (mixing views from two different focus
    settings would silently produce a calibration that's not actually valid
    at either) -- None if calib_capture.py wasn't given --focus-absolute.
    """
    capture_dir = pathlib.Path(capture_dir)
    npz_paths = sorted(capture_dir.glob('*.npz'))
    if not npz_paths:
        raise CalibSolveError(f'no cached corner .npz files found in {capture_dir}')

    frames = []
    image_size = None
    focus_absolute = None
    focus_absolute_seen = False
    for npz_path in npz_paths:
        data = np.load(npz_path)
        corners = np.asarray(data['marker_corners'], dtype=np.float32).reshape(-1, 4, 2)
        ids = np.asarray(data['marker_ids'], dtype=np.int32).reshape(-1)
        size = tuple(int(v) for v in data['image_size'])
        if image_size is None:
            image_size = size
        elif size != image_size:
            raise CalibSolveError(
                f'{npz_path.name} has image_size {size}, expected {image_size} '
                '-- all captures must share one fixed resolution')

        this_focus = int(data['focus_absolute']) if 'focus_absolute' in data.files else None
        if not focus_absolute_seen:
            focus_absolute = this_focus
            focus_absolute_seen = True
        elif this_focus != focus_absolute:
            raise CalibSolveError(
                f'{npz_path.name} has focus_absolute {this_focus}, expected {focus_absolute} '
                '-- all captures in one session must share one locked focus value')

        frames.append((corners, ids))

    return frames, image_size, focus_absolute


def _frame_points(corners, ids, obj_by_id):
    """Pair one frame's detected marker corners with their nominal object points."""
    obj_pts, img_pts = [], []
    for c, mid in zip(corners, ids):
        obj = obj_by_id.get(int(mid))
        if obj is None:
            continue
        obj_pts.append(obj)
        img_pts.append(c)
    if not obj_pts:
        return None, None
    return (
        np.concatenate(obj_pts, axis=0).astype(np.float32),
        np.concatenate(img_pts, axis=0).astype(np.float32))


def solve(frames, board_cfg, image_size, fix_k3=True):
    """
    Run cv2.calibrateCameraExtended over the grid-board detections.

    fix_k3 (default True, per §5 WP1): k3 is often poorly constrained on a
    modest-FOV webcam and tends to overfit noise -- start with the
    5-parameter model with k3 fixed at zero, only relax it (or reach for
    CALIB_RATIONAL_MODEL) if the residual field shows structure.

    Returns (rms_px, K, dist, rvecs, tvecs, std_intrinsics, std_extrinsics,
    per_view_errors_px). rvecs/tvecs/per_view_errors align with the subset
    of `frames` that actually had >=1 recognized marker id, in order --
    see residual_field(), which filters identically.
    """
    obj_by_id = board_object_points(board_cfg)
    object_points, image_points = [], []
    for corners, ids in frames:
        obj, img = _frame_points(corners, ids, obj_by_id)
        if obj is None:
            continue
        object_points.append(obj)
        image_points.append(img.reshape(-1, 1, 2))

    if len(object_points) < 4:
        raise CalibSolveError(
            f'only {len(object_points)} usable views supplied -- need several with varied '
            'tilt to constrain distortion (§5 WP1 capture guidance)')

    flags = cv2.CALIB_FIX_K3 if fix_k3 else 0
    (rms, K, dist, rvecs, tvecs, std_intrinsics, std_extrinsics,
     per_view_errors) = cv2.calibrateCameraExtended(
        object_points, image_points, image_size, None, None, flags=flags)

    return (
        float(rms), K, dist.reshape(-1), rvecs, tvecs,
        std_intrinsics.reshape(-1), std_extrinsics.reshape(-1),
        per_view_errors.reshape(-1))


def residual_field(frames, board_cfg, K, dist, rvecs, tvecs):
    """
    Compute per-corner reprojection residuals, positioned in image space.

    This backs the residual-vector-field plot (§5 WP1) -- the diagnostic
    that catches distortion under-fitting that overall RMS hides, because a
    fine RMS can still average out a systematic radial pattern.

    Returns (positions (M,2), residuals (M,2)) pooled across every used
    view, where position is the detected pixel location and residual is
    (detected - reprojected). Filters `frames` identically to solve() so
    rvecs[i]/tvecs[i] line up with the i-th usable frame.
    """
    obj_by_id = board_object_points(board_cfg)
    positions, residuals = [], []
    vi = 0
    for corners, ids in frames:
        obj, img = _frame_points(corners, ids, obj_by_id)
        if obj is None:
            continue
        proj, _ = cv2.projectPoints(obj, rvecs[vi], tvecs[vi], K, dist)
        proj = proj.reshape(-1, 2)
        detected = img.reshape(-1, 2)
        positions.append(detected)
        residuals.append(detected - proj)
        vi += 1

    return np.concatenate(positions, axis=0), np.concatenate(residuals, axis=0)


def plot_diagnostics(
        out_dir, per_view_errors, positions, residuals,
        image_size, std_intrinsics, param_names=None):
    """
    Write the §5 WP1 diagnostic plots as PNGs under out_dir.

    Covers the per-image RMS histogram, the residual vector field, and the
    parameter sigma bar chart. Returns the dict of output paths, keyed by
    plot name.
    """
    out_dir = pathlib.Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    param_names = param_names or _INTRINSIC_PARAM_NAMES
    paths = {}

    fig, ax = plt.subplots(figsize=(6, 4))
    ax.hist(per_view_errors, bins=max(5, len(per_view_errors) // 2))
    ax.axvline(RMS_GOOD_PX, color='green', linestyle='--', label=f'{RMS_GOOD_PX} px (good)')
    ax.axvline(RMS_STOP_PX, color='red', linestyle='--', label=f'{RMS_STOP_PX} px (stop)')
    ax.set_xlabel('per-image RMS reprojection error (px)')
    ax.set_ylabel('count')
    ax.set_title('Per-image RMS histogram')
    ax.legend()
    fig.tight_layout()
    hist_path = out_dir / 'per_image_rms_hist.png'
    fig.savefig(hist_path, dpi=150)
    plt.close(fig)
    paths['per_image_rms_hist'] = hist_path

    width, height = image_size
    fig, ax = plt.subplots(figsize=(6, 6 * height / width))
    ax.quiver(
        positions[:, 0], positions[:, 1], residuals[:, 0], residuals[:, 1],
        angles='xy', scale_units='xy', scale=0.02, color='crimson', width=0.002)
    ax.set_xlim(0, width)
    ax.set_ylim(height, 0)
    ax.set_aspect('equal')
    ax.set_xlabel('u (px)')
    ax.set_ylabel('v (px)')
    ax.set_title('Residual vector field (arrows scaled 50x)')
    fig.tight_layout()
    field_path = out_dir / 'residual_vector_field.png'
    fig.savefig(field_path, dpi=150)
    plt.close(fig)
    paths['residual_vector_field'] = field_path

    n = min(len(param_names), len(std_intrinsics))
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.bar(param_names[:n], std_intrinsics[:n])
    ax.set_ylabel('parameter sigma')
    ax.set_title('Intrinsic parameter standard deviations')
    fig.tight_layout()
    sigma_path = out_dir / 'parameter_sigma.png'
    fig.savefig(sigma_path, dpi=150)
    plt.close(fig)
    paths['parameter_sigma'] = sigma_path

    return paths


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--captures', type=pathlib.Path, required=True,
        help='directory of cached corner .npz files written by calib_capture.py')
    parser.add_argument(
        '--targets', type=pathlib.Path, default=None,
        help='path to targets.yaml (default: package config)')
    parser.add_argument(
        '--out-yaml', type=pathlib.Path, default=pathlib.Path('camera_info.yaml'))
    parser.add_argument(
        '--out-npz', type=pathlib.Path, default=pathlib.Path('camera_info.npz'))
    parser.add_argument(
        '--out-plots', type=pathlib.Path, default=pathlib.Path('calib_diagnostics'))
    parser.add_argument('--camera-name', default='eval_camera')
    parser.add_argument(
        '--allow-k3', action='store_true',
        help='relax CALIB_FIX_K3 (default fixes k3=0, per §5 WP1)')
    parser.add_argument(
        '--force', action='store_true',
        help='overwrite --out-yaml if it already exists (default: refuse -- this package '
             'calibrates once and reuses the result, see README §4)')
    parser.add_argument(
        '--allow-bad-rms', action='store_true',
        help='write output files even if RMS exceeds RMS_STOP_PX (default: refuse -- this '
             'gate exists because a prior session silently accepted a garbage calibration, '
             'see docs/calibration_handoff.md). Independent of --force: --force governs '
             'overwriting an existing output file, this governs writing a bad one in the '
             'first place -- pass both together if you have a specific reason to force a '
             'known-bad calibration through.')
    args = parser.parse_args(argv)

    if args.out_yaml.exists() and not args.force:
        raise SystemExit(
            f'{args.out_yaml} already exists -- this package calibrates once and reuses '
            'the result (see README §4). Pass --force to intentionally recalibrate (e.g. '
            'after a lens/focus/mount change).')

    targets_path = args.targets or default_config_path('targets.yaml')
    cfg = load_targets(targets_path)
    board_cfg = cfg['calibration_board']

    frames, image_size, focus_absolute = load_captures(args.captures)
    print(f'Loaded {len(frames)} views from {args.captures}, image_size={image_size}')
    if focus_absolute is not None:
        print(f'Captures were locked at focus_absolute={focus_absolute} -- carrying this '
              'through to camera_info.npz so the launch files can re-lock to it.')
    else:
        print('WARNING: captures have no recorded focus_absolute (calib_capture.py was run '
              'without --focus-absolute) -- webcam_aruco.launch.py/eval.launch.py will not '
              'be able to automatically re-lock focus to match this calibration.')

    (rms, K, dist, rvecs, tvecs, std_intrinsics, std_extrinsics,
     per_view_errors) = solve(frames, board_cfg, image_size, fix_k3=not args.allow_k3)

    print(f'Overall RMS reprojection error: {rms:.4f} px')
    if rms > RMS_STOP_PX:
        print(f'STOP: RMS {rms:.4f} px exceeds {RMS_STOP_PX} px -- diagnose before proceeding.')
    elif rms > RMS_GOOD_PX:
        print(f'WARNING: RMS {rms:.4f} px exceeds the {RMS_GOOD_PX} px target.')

    worst = int(np.argmax(per_view_errors))
    print(f'Worst view: index {worst}, RMS {per_view_errors[worst]:.4f} px')
    print('Parameter sigma (fx,fy,cx,cy,k1,k2,p1,p2,k3):')
    for name, sigma in zip(_INTRINSIC_PARAM_NAMES, std_intrinsics):
        print(f'  {name}: {sigma:.6g}')

    # k3 is fixed at 0 (not free) unless --allow-k3 -- its sigma is expected
    # to be exactly 0 in that case and is not itself suspicious.
    free_names = _INTRINSIC_PARAM_NAMES if args.allow_k3 else _INTRINSIC_PARAM_NAMES[:-1]
    zero_sigma = [
        name for name, sigma in zip(_INTRINSIC_PARAM_NAMES, std_intrinsics)
        if name in free_names and sigma == 0.0]
    if zero_sigma:
        print(
            f'WARNING: parameter(s) {zero_sigma} report exactly 0.0 std deviation despite '
            'being free in the solve -- a well-constrained fit should not report exactly-zero '
            'sigma on a free parameter; this can indicate a degenerate/rank-deficient solve '
            'even when RMS looks fine.')

    positions, residuals = residual_field(frames, board_cfg, K, dist, rvecs, tvecs)
    plot_paths = plot_diagnostics(
        args.out_plots, per_view_errors, positions, residuals, image_size, std_intrinsics)
    for name, path in plot_paths.items():
        print(f'Wrote {name} -> {path}')

    if rms > RMS_STOP_PX and not args.allow_bad_rms:
        raise SystemExit(
            f'STOP: RMS {rms:.4f} px exceeds RMS_STOP_PX={RMS_STOP_PX} px -- refusing to '
            f'write {args.out_yaml} / {args.out_npz} (diagnostic plots were still written to '
            f'{args.out_plots}, use them to diagnose). Pass --allow-bad-rms to force writing '
            'through anyway.')

    args.out_yaml.parent.mkdir(parents=True, exist_ok=True)
    save_camera_info(
        args.out_yaml, args.out_npz, K, dist, image_size, camera_name=args.camera_name,
        focus_absolute=focus_absolute)
    print(f'Wrote {args.out_yaml} and {args.out_npz}')
    print(
        'Calibration complete -- commit these files so this camera never needs '
        'recalibrating unless the lens/focus/mount changes.')


if __name__ == '__main__':
    main()
