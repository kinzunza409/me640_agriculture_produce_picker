"""
Data-contract schemas from docs/eval_package_prompt.md section 4.

These are FIXED contracts (decisions already made) — load/save/validate
only, do not redesign the shapes here without going back to the doc.
"""

import datetime
import pathlib

import numpy as np
import yaml


class TargetsError(ValueError):
    """targets.yaml (§4.1) failed schema validation."""


class ConstellationError(ValueError):
    """constellation.yaml (§4.3) failed schema validation."""


def default_config_path(filename):
    """
    Resolve config/<filename> to a real path.

    Prefers the installed package share dir (colcon-built/installed); falls
    back to the source tree at dev-time, before a build. Shared by every
    script/node in this package that reads a config/ file by default
    (targets.yaml, constellation.yaml) — this used to be six near-identical
    private copies of the same function, one per file, before being
    consolidated here.
    """
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate = (
            pathlib.Path(get_package_share_directory('produce_picker_eval'))
            / 'config' / filename
        )
        if candidate.exists():
            return candidate
    except Exception:
        pass
    return pathlib.Path(__file__).resolve().parent.parent / 'config' / filename


# ---------------------------------------------------------------------------
# targets.yaml (§4.1) — single source of truth for all printed targets.
# ---------------------------------------------------------------------------

def load_targets(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    _validate_targets(data)
    return data


def save_targets(path, data):
    _validate_targets(data)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)


def _validate_targets(data):
    required_top = {
        'range_dictionary', 'board_dictionary', 'cube', 'ee_tag', 'calibration_board',
    }
    missing = required_top - data.keys()
    if missing:
        raise TargetsError(f'targets.yaml missing top-level keys: {missing}')

    cube = data['cube']
    for key in ('edge_m', 'marker_length_m', 'sheet_m', 'faces'):
        if key not in cube:
            raise TargetsError(f'targets.yaml cube missing key: {key}')

    ee = data['ee_tag']
    for key in (
            'type', 'markers_x', 'markers_y', 'marker_length_m',
            'marker_separation_m', 'first_marker_id'):
        if key not in ee:
            raise TargetsError(f'targets.yaml ee_tag missing key: {key}')

    board = data['calibration_board']
    for key in (
            'type', 'markers_x', 'markers_y', 'marker_length_m',
            'marker_separation_m', 'first_marker_id'):
        if key not in board:
            raise TargetsError(f'targets.yaml calibration_board missing key: {key}')

    # Rule (§4.1): IDs disjoint within range_dictionary — the cube and EE
    # array are in frame simultaneously during eval runs. ee_tag is a
    # markers_x*markers_y grid array (docs/eval_handoff.md), not one id.
    # No floor_tags: dropped by user decision (chassis cube + EE grid only).
    ee_count = ee['markers_x'] * ee['markers_y']
    ee_ids = range(ee['first_marker_id'], ee['first_marker_id'] + ee_count)
    ids = list(cube['faces'].values()) + list(ee_ids)
    if len(ids) != len(set(ids)):
        raise TargetsError(f'marker IDs in range_dictionary are not disjoint: {ids}')


# ---------------------------------------------------------------------------
# camera_info.yaml (§4.2) — camera_info_manager-loadable + accompanying .npz.
# ---------------------------------------------------------------------------

def save_camera_info(
        yaml_path, npz_path, K, dist, image_size, camera_name='eval_camera',
        focus_absolute=None):
    """
    Write camera_info.yaml plus a matching .npz.

    K: 3x3 camera matrix. dist: distortion coeffs (len 5 -> plumb_bob,
    len 8 -> rational_polynomial). image_size: (width, height).

    focus_absolute: the v4l2 focus_absolute value locked during capture (see
    calib_capture.py's --focus-absolute), if any. Intrinsics are only valid
    at the focus they were calibrated at, so this is threaded through so the
    launch files can re-lock the camera to the exact same value before
    recording -- but it's stored ONLY in the .npz, never in camera_info.yaml,
    since that file must stay a strict sensor_msgs/CameraInfo-shaped YAML for
    camera_info_manager (usb_cam's loader) to accept it.
    """
    K = np.asarray(K, dtype=float).reshape(3, 3)
    dist = np.asarray(dist, dtype=float).reshape(-1)
    width, height = int(image_size[0]), int(image_size[1])
    distortion_model = 'rational_polynomial' if dist.size > 5 else 'plumb_bob'

    projection = np.zeros((3, 4))
    projection[:3, :3] = K

    data = {
        'image_width': width,
        'image_height': height,
        'camera_name': camera_name,
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': K.flatten().tolist()},
        'distortion_model': distortion_model,
        'distortion_coefficients': {
            'rows': 1, 'cols': int(dist.size), 'data': dist.tolist()},
        'rectification_matrix': {
            'rows': 3, 'cols': 3, 'data': np.eye(3).flatten().tolist()},
        'projection_matrix': {'rows': 3, 'cols': 4, 'data': projection.flatten().tolist()},
    }
    with open(yaml_path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)

    npz_fields = {'K': K, 'dist': dist, 'image_size': np.array([width, height])}
    if focus_absolute is not None:
        npz_fields['focus_absolute'] = np.array(int(focus_absolute))
    np.savez(npz_path, **npz_fields)


def load_focus_absolute(npz_path):
    """
    Return the focus_absolute locked at calibration time, or None if unknown.

    None covers both "camera_info.npz doesn't exist yet" (no calibration run)
    and "it exists but calib_capture.py wasn't given --focus-absolute" --
    either way, callers should treat None as "nothing to re-lock."
    """
    try:
        npz = np.load(npz_path)
    except (FileNotFoundError, OSError):
        return None
    if 'focus_absolute' not in npz.files:
        return None
    return int(npz['focus_absolute'])


def load_camera_info(yaml_path):
    with open(yaml_path) as f:
        data = yaml.safe_load(f)
    K = np.array(data['camera_matrix']['data'], dtype=float).reshape(3, 3)
    dist = np.array(data['distortion_coefficients']['data'], dtype=float)
    image_size = (data['image_width'], data['image_height'])
    return K, dist, image_size


def load_camera_info_npz(npz_path):
    npz = np.load(npz_path)
    return npz['K'], npz['dist'], tuple(int(v) for v in npz['image_size'])


# ---------------------------------------------------------------------------
# constellation.yaml (§4.3) — flat corner-list interface, output of WP2.
# Corner indices follow OpenCV ArUco convention: 0 = top-left, clockwise.
# ---------------------------------------------------------------------------

def save_constellation(
        path, markers, rms_reprojection_px, faces=None,
        frame_id='cube_frame', solved_at=None):
    """
    Write constellation.yaml.

    markers: dict[int, (4,3) array-like] corners in cube_frame, metres.
    faces: optional dict[str, dict] human-readable metadata, not the
    interface — downstream PnP consumes `markers` directly.
    """
    if solved_at is None:
        solved_at = datetime.datetime.now(datetime.timezone.utc).isoformat()

    data = {
        'frame_id': frame_id,
        'solved_at': solved_at,
        'rms_reprojection_px': float(rms_reprojection_px),
        'markers': {
            int(mid): np.asarray(corners, dtype=float).tolist()
            for mid, corners in markers.items()
        },
    }
    if faces:
        data['faces'] = faces
    _validate_constellation(data)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)


def load_constellation(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    _validate_constellation(data)
    data['markers'] = {int(k): np.array(v, dtype=float) for k, v in data['markers'].items()}
    return data


def _validate_constellation(data):
    for key in ('frame_id', 'solved_at', 'rms_reprojection_px', 'markers'):
        if key not in data:
            raise ConstellationError(f'constellation.yaml missing key: {key}')
    for mid, corners in data['markers'].items():
        arr = np.asarray(corners, dtype=float)
        if arr.shape != (4, 3):
            raise ConstellationError(
                f'constellation.yaml marker {mid} must be 4 corners x 3 '
                f'coords, got shape {arr.shape}')
