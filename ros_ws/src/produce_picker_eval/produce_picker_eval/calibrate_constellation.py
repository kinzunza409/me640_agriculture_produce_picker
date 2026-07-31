"""
WP2 (§5): bundle-adjust the cube's real face geometry from many-angle views.

The cube is "rigid, not precise" (§2) — its five ArUco faces are hot-glued,
not machined, so their true poses are solved from data rather than assumed
from `targets.yaml`'s nominal 15 cm edge. This module takes a capture of the
stationary robot spun in place in front of a fixed, calibrated camera and
runs `scipy.optimize.least_squares` jointly over per-face SE(3) corrections
and per-frame camera poses, minimizing total reprojection error. One face
(default 'front') is held at cube-frame identity to remove gauge freedom.
The result is written as `constellation.yaml` (§4.3) via
`contracts.save_constellation`.

Intermediate detection-cache format (input to this module; WP3's
`aruco_detector.py` is the intended real producer, built in parallel — this
is the documented handoff so it can align with it later):

A JSON file holding a list of per-frame detections, one entry per frame::

    [
      {
        "frame_index": 0,
        "image": "frame_000000.png",   # optional, may be null/omitted
        "markers": {
          "0": [[123.4, 56.7], [234.1, 58.2], [231.5, 167.9], [120.2, 165.3]],
          "4": [[...], [...], [...], [...]]
        }
      },
      ...
    ]

`markers` keys are marker IDs as JSON strings (JSON object keys are always
strings); values are the 4 image-pixel corners in OpenCV ArUco convention
(0=top-left, 1=top-right, 2=bottom-right, 3=bottom-left) — the same
convention `cv2.aruco.detectMarkers` already returns per marker (each as a
(1,4,2) float32 array), so a real detector's output needs only an
`array[0].tolist()` to match this schema. Marker IDs outside the cube's
faces (e.g. the EE tag or floor tags, which share the range dictionary) are
silently ignored by `solve_constellation` — a frame may freely contain them.

See `load_detections` / `save_detections` for the Python-side (de)serializer.
"""

import argparse
import json
import pathlib

import cv2
import numpy as np
from produce_picker_eval.contracts import (
    default_config_path,
    load_camera_info,
    load_camera_info_npz,
    load_targets,
    save_constellation,
)
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

# Per-face (outward normal, in-plane U [right], V [up]) basis for the
# idealized cube, used ONLY to seed the optimizer (initial per-frame camera
# poses via solvePnP, and the zero point of each face's SE(3) correction).
# It is not the answer -- `solve_constellation` refines every face away from
# this nominal geometry using the actual detections. Matches the winding
# convention of testing/synth.py's _CUBE_FACE_BASIS (kept as a separate
# copy here since that module is documented as synthetic-test-only). Only
# front/left/top are populated -- REDUCED SCOPE (user decision): the
# physical cube only carries markers on 3 of its 5 faces, no right/back.
_CUBE_FACE_BASIS = {
    'front': (np.array([0., 0., 1.]), np.array([1., 0., 0.]), np.array([0., 1., 0.])),
    'left':  (np.array([-1., 0., 0.]), np.array([0., 0., 1.]), np.array([0., 1., 0.])),
    'top':   (np.array([0., 1., 0.]), np.array([1., 0., 0.]), np.array([0., 0., -1.])),
}

# RMS thresholds for the §3.3 quality gate, analogous to calib_solve.py's
# RMS_GOOD_PX/RMS_STOP_PX. This is marker-corner reprojection error in the
# same units/camera as WP1, so WP1's 0.3/1.0 px are a reasonable anchor --
# but this solve carries more free parameters per observation (a per-face
# SE(3) correction and a per-frame camera pose, jointly) and a hot-glued,
# non-machined cube (§2) whose real geometry is less constrained than a
# rigid printed board, so some slack over WP1's numbers is justified.
# test_calibrate_constellation.py's noise-free BA-recovery test (a genuinely
# good solve) reports rms < 0.05 px, well inside GOOD; these thresholds are
# picked to comfortably admit that kind of solve while still catching the
# kind of gross failure this gate exists for (e.g. the 24-million-pixel RMS
# produced by feeding this module a garbage camera_info.npz, see
# docs/calibration_handoff.md).
CONSTELLATION_RMS_GOOD_PX = 0.5
CONSTELLATION_RMS_STOP_PX = 2.0


# ---------------------------------------------------------------------------
# Detection cache (de)serialization -- see module docstring for the schema.
# ---------------------------------------------------------------------------

def load_detections(path):
    """
    Load per-frame ArUco detections from the intermediate cache format.

    Returns list[dict[int, np.ndarray]] -- one dict per frame (in file
    order), marker_id -> (4,2) image-pixel corners.
    """
    with open(path) as f:
        raw = json.load(f)
    frames = []
    for entry in raw:
        frames.append({
            int(mid): np.asarray(corners, dtype=float).reshape(4, 2)
            for mid, corners in entry['markers'].items()
        })
    return frames


def save_detections(path, frames, image_paths=None):
    """
    Write per-frame ArUco detections to the intermediate cache format.

    frames: list[dict[int, (4,2) array-like]], one dict per frame.
    image_paths: optional list[str], same length as frames, for traceability
    back to the source image.
    """
    entries = []
    for i, frame in enumerate(frames):
        entries.append({
            'frame_index': i,
            'image': image_paths[i] if image_paths else None,
            'markers': {
                str(int(mid)): np.asarray(corners, dtype=float).tolist()
                for mid, corners in frame.items()
            },
        })
    with open(path, 'w') as f:
        json.dump(entries, f, indent=2)


# ---------------------------------------------------------------------------
# Nominal seed geometry.
# ---------------------------------------------------------------------------

def nominal_face_corners(cube_cfg):
    """
    Build the idealized per-face corner seed from targets.yaml's cube block.

    Returns (corners_by_id, face_by_id): dict[marker_id -> (4,3) array] and
    dict[marker_id -> face_name]. See the `_CUBE_FACE_BASIS` note above --
    this is an optimizer seed, not the solved geometry.
    """
    edge = cube_cfg['edge_m']
    marker_h = cube_cfg['marker_length_m'] / 2.0
    half_edge = edge / 2.0

    corners_by_id = {}
    face_by_id = {}
    for name, marker_id in cube_cfg['faces'].items():
        normal, u, v = _CUBE_FACE_BASIS[name]
        center = normal * half_edge
        corners = np.array([
            center - u * marker_h + v * marker_h,  # top-left
            center + u * marker_h + v * marker_h,  # top-right
            center + u * marker_h - v * marker_h,  # bottom-right
            center - u * marker_h - v * marker_h,  # bottom-left
        ])
        corners_by_id[marker_id] = corners
        face_by_id[marker_id] = name
    return corners_by_id, face_by_id


def _apply_delta(nominal_corners, rvec, tvec):
    """Apply an SE(3) correction to a face's corners, about their centroid."""
    centroid = nominal_corners.mean(axis=0)
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float))
    local = nominal_corners - centroid
    return (R @ local.T).T + centroid + tvec


def init_camera_pose(frame, nominal_corners, K, dist):
    """Seed one frame's camera pose via solvePnP against the nominal cube."""
    obj_pts, img_pts = [], []
    for marker_id, img_corners in frame.items():
        if marker_id not in nominal_corners:
            continue
        obj_pts.append(nominal_corners[marker_id])
        img_pts.append(img_corners)
    if not obj_pts:
        raise ValueError('frame has no cube-face markers to seed a camera pose from')
    obj_pts = np.concatenate(obj_pts, axis=0)
    img_pts = np.concatenate(img_pts, axis=0)
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError('initial camera-pose solvePnP failed for a frame')
    return rvec.ravel(), tvec.ravel()


# ---------------------------------------------------------------------------
# Bundle adjustment.
# ---------------------------------------------------------------------------

def _unpack_face_corners(x, nominal_corners, free_ids):
    corners = dict(nominal_corners)
    for j, marker_id in enumerate(free_ids):
        rvec = x[j * 6:j * 6 + 3]
        tvec = x[j * 6 + 3:j * 6 + 6]
        corners[marker_id] = _apply_delta(nominal_corners[marker_id], rvec, tvec)
    return corners


def _unpack_camera_pose(x, free_ids, frame_index):
    off = len(free_ids) * 6 + frame_index * 6
    return x[off:off + 3], x[off + 3:off + 6]


def _residuals(x, frames, nominal_corners, free_ids, K, dist):
    face_corners = _unpack_face_corners(x, nominal_corners, free_ids)
    chunks = []
    for i, frame in enumerate(frames):
        rvec, tvec = _unpack_camera_pose(x, free_ids, i)
        for marker_id, img_corners in frame.items():
            if marker_id not in face_corners:
                continue
            proj, _ = cv2.projectPoints(face_corners[marker_id], rvec, tvec, K, dist)
            chunks.append((proj.reshape(-1, 2) - img_corners).ravel())
    return np.concatenate(chunks)


def _per_face_rms(x, frames, nominal_corners, free_ids, face_by_id, K, dist):
    face_corners = _unpack_face_corners(x, nominal_corners, free_ids)
    sq_by_face = {}
    for i, frame in enumerate(frames):
        rvec, tvec = _unpack_camera_pose(x, free_ids, i)
        for marker_id, img_corners in frame.items():
            if marker_id not in face_corners:
                continue
            proj, _ = cv2.projectPoints(face_corners[marker_id], rvec, tvec, K, dist)
            err = np.linalg.norm(proj.reshape(-1, 2) - img_corners, axis=1)
            name = face_by_id.get(marker_id, str(marker_id))
            sq_by_face.setdefault(name, []).extend((err ** 2).tolist())
    return {name: float(np.sqrt(np.mean(v))) for name, v in sq_by_face.items()}


def _corners_to_pose(corners):
    """Turn 4 solved corners into a [tx,ty,tz,qx,qy,qz,qw] pose (metadata only)."""
    origin = corners.mean(axis=0)
    x_axis = corners[1] - corners[0]  # top-left -> top-right
    v = corners[3] - corners[0]       # top-left -> bottom-left
    x_axis = x_axis / np.linalg.norm(x_axis)
    z_axis = np.cross(v, x_axis)
    z_axis = z_axis / np.linalg.norm(z_axis)
    y_axis = np.cross(z_axis, x_axis)
    R = np.stack([x_axis, y_axis, z_axis], axis=1)
    quat = Rotation.from_matrix(R).as_quat()  # [x, y, z, w]
    return [float(v) for v in origin] + [float(v) for v in quat]


def solve_constellation(
        frames, K, dist, cube_cfg, fixed_face='front',
        loss='soft_l1', f_scale=1.0, verbose=0):
    """
    Bundle-adjust per-face SE(3) corrections + per-frame camera poses.

    frames: list[dict[marker_id -> (4,2) image corners]], one dict per
    frame (see module docstring / `load_detections` for the on-disk cache
    this is loaded from).
    K, dist: camera intrinsics (see `contracts.load_camera_info[_npz]`),
    from a stationary, already-calibrated camera (WP1).
    cube_cfg: targets.yaml's `cube` block (i.e. `load_targets(...)['cube']`).
    fixed_face: face name held at cube-frame identity to remove gauge
    freedom (§5 WP2).
    loss, f_scale: passed straight to `scipy.optimize.least_squares` --
    robust loss so a handful of bad detections don't dominate the solve.

    Returns (markers, rms_reprojection_px, faces, per_face_rms):
    markers is dict[marker_id -> (4,3)] in cube_frame (the §4.3 payload);
    faces is dict[face_name -> {'marker_id':.., 'T_cube_face': [...]}]
    human-readable metadata (not the interface); per_face_rms is
    dict[face_name -> px], for reporting.
    """
    if fixed_face not in cube_cfg['faces']:
        raise ValueError(f'fixed_face {fixed_face!r} not in cube_cfg faces')

    nominal_corners, face_by_id = nominal_face_corners(cube_cfg)
    fixed_id = cube_cfg['faces'][fixed_face]

    frames = [f for f in frames if any(mid in nominal_corners for mid in f)]
    if not frames:
        raise ValueError('no frames contain any cube-face marker detections')

    observed_ids = {mid for frame in frames for mid in frame}
    free_ids = [
        mid for mid in sorted(nominal_corners)
        if mid != fixed_id and mid in observed_ids
    ]

    x0 = np.zeros(len(free_ids) * 6 + len(frames) * 6)
    for i, frame in enumerate(frames):
        rvec, tvec = init_camera_pose(frame, nominal_corners, K, dist)
        off = len(free_ids) * 6 + i * 6
        x0[off:off + 3] = rvec
        x0[off + 3:off + 6] = tvec

    result = least_squares(
        _residuals, x0, loss=loss, f_scale=f_scale, verbose=verbose,
        args=(frames, nominal_corners, free_ids, K, dist))

    face_corners = _unpack_face_corners(result.x, nominal_corners, free_ids)
    res = _residuals(result.x, frames, nominal_corners, free_ids, K, dist).reshape(-1, 2)
    point_err = np.linalg.norm(res, axis=1)
    rms = float(np.sqrt(np.mean(point_err ** 2)))
    per_face_rms = _per_face_rms(
        result.x, frames, nominal_corners, free_ids, face_by_id, K, dist)

    faces = {}
    for marker_id, corners in face_corners.items():
        faces[face_by_id[marker_id]] = {
            'marker_id': int(marker_id),
            'T_cube_face': _corners_to_pose(corners),
        }
    return face_corners, rms, faces, per_face_rms


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--targets', type=pathlib.Path, default=None,
        help='path to targets.yaml (default: package config)')
    parser.add_argument(
        '--detections', type=pathlib.Path, required=True,
        help='path to the detection cache JSON (see module docstring for the schema)')
    parser.add_argument(
        '--camera-info', type=pathlib.Path, required=True,
        help='WP1 camera_info .npz or .yaml (see contracts.save_camera_info)')
    parser.add_argument(
        '--out', type=pathlib.Path, default=None,
        help='output constellation.yaml path (default: alongside targets.yaml)')
    parser.add_argument(
        '--fixed-face', default='front',
        help='face held at cube-frame identity to remove gauge freedom')
    parser.add_argument(
        '--loss', default='soft_l1',
        choices=['soft_l1', 'huber', 'linear', 'cauchy', 'arctan'],
        help='robust loss passed to scipy.optimize.least_squares')
    parser.add_argument(
        '--f-scale', type=float, default=1.0,
        help='robust-loss inlier scale, in pixels')
    parser.add_argument(
        '--allow-bad-constellation', action='store_true',
        help='write constellation.yaml even if a configured face was never observed, or RMS '
             f'exceeds CONSTELLATION_RMS_STOP_PX ({CONSTELLATION_RMS_STOP_PX} px). Default: '
             'refuse -- see docs/calibration_handoff.md for the failure mode this gate exists '
             'to catch (a never-observed face silently written at untouched nominal geometry '
             'with no signal it is fake, or a solve fed a nonsense camera model).')
    args = parser.parse_args(argv)

    targets_path = args.targets or default_config_path('targets.yaml')
    out_path = args.out or (targets_path.parent / 'constellation.yaml')

    cfg = load_targets(targets_path)
    cube_cfg = cfg['cube']
    frames = load_detections(args.detections)
    if args.camera_info.suffix == '.npz':
        K, dist, _ = load_camera_info_npz(args.camera_info)
    else:
        K, dist, _ = load_camera_info(args.camera_info)

    print(f"Bundle-adjusting the cube's real face geometry from {args.detections} "
          f'(fixed_face={args.fixed_face!r}) -> {out_path}')
    print(f'Loaded {len(frames)} frames from {args.detections}')

    # Coverage diagnostic BEFORE solving: which configured faces were ever
    # observed at all, and -- more importantly -- which PAIRS were ever seen
    # TOGETHER in the same frame. A face only gets linked into the shared
    # cube frame via a frame that also shows fixed_face (directly, or
    # transitively through a chain of co-observed pairs) -- a face with zero
    # co-occurrence with everything else is not actually constrained by this
    # data, even if it was "observed" in isolation.
    face_ids = cfg['cube']['faces']
    observed_ids = {mid for frame in frames for mid in frame}
    never_observed = [name for name, mid in face_ids.items() if mid not in observed_ids]
    if never_observed:
        print(f'WARNING: face(s) {never_observed} have ZERO detections in {args.detections} -- '
              'they will be written to constellation.yaml at their untouched NOMINAL/idealized '
              'geometry, not a real solved value. Re-capture with these faces in frame before '
              'trusting the result.')

    # Never-co-observed pairs stay a strong warning, not a hard block (§3.3):
    # unlike a never-observed face (which is unconstrained and silently
    # written at fake nominal geometry), a co-observed-zero pair can still be
    # indirectly constrained through a third face's frames (e.g. left-front
    # and front-top views chain left<->top through front), so it is not
    # necessarily unconstrained garbage -- only a face with literally zero
    # detections anywhere is. Refusing to write here as well would make some
    # legitimate 3-of-5-face capture geometries impossible to ever pass.
    face_names = sorted(face_ids)
    for i, name_a in enumerate(face_names):
        for name_b in face_names[i + 1:]:
            id_a, id_b = face_ids[name_a], face_ids[name_b]
            co_count = sum(1 for f in frames if id_a in f and id_b in f)
            if co_count == 0 and id_a in observed_ids and id_b in observed_ids:
                print(f'WARNING: faces {name_a!r} and {name_b!r} were each observed, but never '
                      'together in the same frame -- their relative geometry is not directly '
                      'constrained by this data (only indirectly, if at all, through a third '
                      'face). Capture some views showing both at once for a solid solve.')

    markers, rms, faces, per_face_rms = solve_constellation(
        frames, K, dist, cube_cfg, fixed_face=args.fixed_face,
        loss=args.loss, f_scale=args.f_scale)

    print(f'RMS reprojection error: {rms:.3f} px')
    for name, err in sorted(per_face_rms.items()):
        print(f'  face {name}: {err:.3f} px RMS')
    if rms > CONSTELLATION_RMS_STOP_PX:
        print(f'STOP: RMS {rms:.3f} px exceeds {CONSTELLATION_RMS_STOP_PX} px -- diagnose '
              'before proceeding.')
    elif rms > CONSTELLATION_RMS_GOOD_PX:
        print(f'WARNING: RMS {rms:.3f} px exceeds the {CONSTELLATION_RMS_GOOD_PX} px target.')
    if never_observed:
        print(f'Reminder: {never_observed} above is/are still nominal, not solved -- see the '
              'WARNING above.')

    if never_observed and not args.allow_bad_constellation:
        raise SystemExit(
            f'STOP: face(s) {never_observed} have zero detections -- refusing to write '
            f'{out_path} with fake nominal geometry silently standing in for a real solve. '
            'Re-run constellation_capture.py to fill the gap, or pass '
            '--allow-bad-constellation to force it through anyway.')
    if rms > CONSTELLATION_RMS_STOP_PX and not args.allow_bad_constellation:
        raise SystemExit(
            f'STOP: RMS {rms:.3f} px exceeds CONSTELLATION_RMS_STOP_PX='
            f'{CONSTELLATION_RMS_STOP_PX} px -- refusing to write {out_path}. Pass '
            '--allow-bad-constellation to force writing through anyway.')

    save_constellation(out_path, markers, rms, faces=faces)
    print(f'Wrote {out_path}')
    print(
        'Next step: if the warnings above are clear and the per-face RMS numbers look '
        'consistent with each other (no dramatic outlier), commit this file -- like '
        'camera_info.yaml, it only needs redoing if the physical cube is rebuilt/reglued. '
        'If a face was never observed or never co-observed with another, re-run '
        'constellation_capture.py to fill the gap and re-solve rather than trusting this file '
        'as-is.')


if __name__ == '__main__':
    main()
