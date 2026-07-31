"""
§6.2-style tests for ground_truth_pose_node.py's plain pose-solve functions.

Two sections, mirroring the module's own chassis/EE split: neither rclpy
Node is spun -- solve_chassis_pose()/solve_ee_pose() are plain functions
precisely so they are unit-testable this way. Builds synthetic targets via
testing/synth.py (nominal_cube_target for chassis, ee_grid_target for the
EE array) rather than needing real hardware captures.
"""

import pathlib

import cv2
import numpy as np
from produce_picker_eval.aruco_detector import CORNER_NAMES, ee_grid_object_points
from produce_picker_eval.contracts import load_targets
from produce_picker_eval.ground_truth_pose_node import (
    marker_corners_from_detections,
    solve_chassis_pose,
    solve_ee_pose,
)
import pytest
from testing.synth import ee_grid_target, look_at_pose, nominal_cube_target, render
from vision_msgs.msg import (
    Detection3D,
    Detection3DArray,
    ObjectHypothesis,
    ObjectHypothesisWithPose,
)

CONFIG_PATH = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'targets.yaml'
K = np.array([[1370., 0., 960.], [0., 1370., 540.], [0., 0., 1.]])
DIST = np.zeros(5)
IMAGE_SIZE = (1920, 1080)


@pytest.fixture
def cfg():
    return load_targets(CONFIG_PATH)


def _visible_gt_corners(gt):
    return {mid: v['corners_img'] for mid, v in gt.items() if v['visible']}


# ---------------------------------------------------------------------------
# Chassis (WP3): constellation solve, quality-flag/degraded-inflation gate.
# ---------------------------------------------------------------------------

@pytest.fixture
def cube_target(cfg):
    return nominal_cube_target(cfg)


@pytest.fixture
def constellation(cube_target):
    """§4.3-shaped constellation dict, built from the idealized synthetic cube."""
    return {'markers': {face.marker_id: face.corners_local for face in cube_target.faces}}


def test_chassis_round_trip_noise_free(cube_target, constellation):
    """§6.2 test 1: recovered pose within 1e-3 m / 1e-3 rad, quality flag 'ok'."""
    T_true = look_at_pose((-1.2, 1.6, 2.0), target_pos=(0, 0, 0), up=(0, -1, 0))
    _, gt = render(K, DIST, IMAGE_SIZE, cube_target, T_true)
    marker_corners = _visible_gt_corners(gt)
    assert len(marker_corners) >= 2, 'need >=2 faces for a well-posed test'

    T, covariance, quality = solve_chassis_pose(K, DIST, constellation, marker_corners)

    assert T is not None
    assert not quality.degraded
    assert quality.reason == 'ok'
    assert quality.num_faces_visible == len(marker_corners)
    assert np.linalg.norm(T[:3, :3] - T_true[:3, :3]) < 1e-3
    assert np.linalg.norm(T[:3, 3] - T_true[:3, 3]) < 1e-3
    assert covariance.shape == (6, 6)
    assert np.allclose(covariance, covariance.T)
    # Eigenvalues of a valid covariance must be non-negative (psd, up to fp noise).
    assert np.linalg.eigvalsh(covariance).min() > -1e-12


def test_chassis_quality_flag_single_face_degraded(cfg, cube_target, constellation):
    """
    §6.2 test 3 / WP3 quality gate: a near-axial, single-face view is degraded.

    Mirrors test_synth.py's near-axial vs. oblique camera poses -- the same
    mechanism that produces the flip ambiguity there is exactly what this
    gate must catch.
    """
    T_head_on = look_at_pose((-0.05, 0.03, 2.0), target_pos=(0, 0, 0), up=(0, -1, 0))
    _, gt = render(K, DIST, IMAGE_SIZE, cube_target, T_head_on)
    marker_corners = _visible_gt_corners(gt)
    assert len(marker_corners) == 1, 'test setup should see exactly one face'

    T, covariance, quality = solve_chassis_pose(K, DIST, constellation, marker_corners)

    assert T is not None  # still solved and published, just flagged
    assert quality.degraded
    assert quality.reason == 'single_face'
    assert quality.num_faces_visible == 1
    assert covariance is not None


def test_chassis_quality_flag_multi_face_not_degraded(cube_target, constellation):
    """The oblique multi-face view (>=2 non-coplanar faces) is NOT degraded."""
    T_oblique = look_at_pose((-1.2, 1.6, 2.0), target_pos=(0, 0, 0), up=(0, -1, 0))
    _, gt = render(K, DIST, IMAGE_SIZE, cube_target, T_oblique)
    marker_corners = _visible_gt_corners(gt)
    assert len(marker_corners) >= 2

    _, _, quality = solve_chassis_pose(K, DIST, constellation, marker_corners)

    assert not quality.degraded
    assert quality.reason == 'ok'


def test_chassis_quality_flag_coplanar_multi_marker_degraded():
    """
    Two markers, both visible, but coplanar (e.g. glued to the same panel) -> degraded.

    This is the "only coplanar faces are visible" half of the WP3 gate,
    distinct from "only one face visible": num_faces_visible > 1 here, so
    this specifically exercises the SVD-based _is_coplanar() check rather
    than the single-face short-circuit.
    """
    def _square(cx, cy, z, half=0.03):
        return np.array([
            [cx - half, cy + half, z], [cx + half, cy + half, z],
            [cx + half, cy - half, z], [cx - half, cy - half, z]])

    constellation = {'markers': {
        100: _square(-0.06, 0.0, 0.075),
        101: _square(0.06, 0.0, 0.075),
    }}
    rvec = np.array([0.1, 0.2, 0.05])
    tvec = np.array([0.0, 0.0, 2.0])
    marker_corners = {}
    for marker_id, obj in constellation['markers'].items():
        proj, _ = cv2.projectPoints(obj, rvec, tvec, K, DIST)
        marker_corners[marker_id] = proj.reshape(4, 2)

    T, covariance, quality = solve_chassis_pose(K, DIST, constellation, marker_corners)

    assert T is not None
    assert quality.num_faces_visible == 2
    assert quality.degraded
    assert quality.reason == 'coplanar_faces'


def test_chassis_no_markers_visible_returns_no_solve(constellation):
    T, covariance, quality = solve_chassis_pose(K, DIST, constellation, {})
    assert T is None
    assert covariance is None
    assert quality.degraded
    assert quality.reason == 'no_markers'
    assert quality.num_faces_visible == 0


def test_marker_corners_from_detections_round_trip():
    """Inverse of aruco_detector's message-packing convention (its module docstring)."""
    corners = np.array([[10.0, 20.0], [30.0, 20.0], [30.0, 40.0], [10.0, 40.0]])

    det = Detection3D()
    det.id = 'DICT_4X4_250:0'
    results = []
    for idx, name in enumerate(CORNER_NAMES):
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis = ObjectHypothesis(class_id=name, score=0.0)
        hyp.pose.pose.position.x = float(corners[idx, 0])
        hyp.pose.pose.position.y = float(corners[idx, 1])
        results.append(hyp)
    det.results = results

    other_dict_det = Detection3D()
    other_dict_det.id = 'DICT_5X5_100:0'  # calibration-board pass, must be ignored
    other_dict_det.results = results

    msg = Detection3DArray()
    msg.detections = [det, other_dict_det]

    out = marker_corners_from_detections(msg, 'DICT_4X4_250')

    assert set(out) == {0}
    assert np.allclose(out[0], corners)


# NOTE (§6.2 test 2, noise sweep): intentionally not implemented here, per
# the task's explicit time-budget prioritization. What was tried: rendering
# with corner_noise_sigma_px in [0.1, 0.5, 1.0], running the *real* detector
# (detect_markers(), not the exact ground-truth corners) and feeding its
# output into solve_chassis_pose() over 10 seeded realizations per level.
# The trend was directionally right (observed position-error scatter and
# the mean sqrt(trace(covariance[:3,:3])) both grew with sigma, and were
# within a small factor of each other), but is contaminated by the
# synthetic renderer's own systematic sub-pixel detector bias (a few px on
# some corners, e.g. from warpPerspective interpolation -- see
# test_aruco_detector.py's CORNER_TOL_PX), which dominates over the
# injected noise at the low end of the sweep and makes a tight, reliable
# pass/fail assertion impractical without a larger/more careful study. A
# follow-up should either bypass the image round trip (inject pixel noise
# directly onto ground-truth corners) or characterize/subtract the
# renderer's own bias first.


# ---------------------------------------------------------------------------
# EE tag (WP4): planar grid-array solve (IPPE_SQUARE/IPPE), no quality-flag
# machinery -- see ground_truth_pose_node.py's module docstring for why the
# EE target changed from a single marker to a 4x4 ArUco array
# (docs/eval_handoff.md item 1) and why no QualityFlag is needed here.
# ---------------------------------------------------------------------------

# Oblique (not head-on) view: ~24 deg off the array's boresight, kept
# identical to the old single-marker design's test pose so the
# more-markers-tightens-covariance comparison below is apples-to-apples --
# verified by construction to sit well clear of the classic planar flip-
# ambiguity boundary (worst near head-on) while still recovering an
# essentially exact noise-free pose and producing a strongly anisotropic
# covariance -- i.e. the properties the tests below rely on.
EE_CAM_POS = (0.3, 0.3, 1.0)


@pytest.fixture
def ee_target(cfg):
    return ee_grid_target(cfg['ee_tag'], cfg['range_dictionary'])


@pytest.fixture
def ee_object_points(cfg):
    return ee_grid_object_points(cfg['ee_tag'])


def test_ee_round_trip_noise_free(ee_target, ee_object_points):
    """
    §6.2 test 1 (WP4 variant): recovered pose within 1e-3 m / 1e-3 rad, full array visible.

    Unlike the old single-marker design (whose orientation tolerance had to
    be a full order of magnitude looser -- see the covariance-structure
    test below for the residual weakness that doesn't go away), the full
    16-marker array's much wider baseline round-trips BOTH position and
    orientation tightly even at zero noise. This is the whole point of
    building an array instead of a single tag (§2's cube-vs-planar-tag
    reasoning applies here too: a wider planar footprint is far better-
    conditioned, even though it's still planar).
    """
    T_true = look_at_pose(EE_CAM_POS, target_pos=(0, 0, 0), up=(0, -1, 0))
    _, gt = render(K, DIST, IMAGE_SIZE, ee_target, T_true)
    marker_corners = _visible_gt_corners(gt)
    assert len(marker_corners) == len(ee_target.faces), 'test setup should see the whole array'

    T, covariance = solve_ee_pose(K, DIST, marker_corners, ee_object_points)

    assert T is not None
    assert np.linalg.norm(T[:3, 3] - T_true[:3, 3]) < 1e-3
    assert np.linalg.norm(T[:3, :3] - T_true[:3, :3]) < 1e-3
    assert covariance.shape == (6, 6)
    assert np.allclose(covariance, covariance.T)
    assert np.linalg.eigvalsh(covariance).min() > -1e-12


def test_ee_covariance_structure_depth_and_rotation_weak(ee_target, ee_object_points):
    """
    §6.2 test 2 (WP4 variant): covariance stays honest even for the full array.

    Qualitative structural assertion only (not a tight numeric bound), per
    the task's guidance and the chassis noise-sweep NOTE above on what to
    avoid (a tight bound is flaky; this is not that). A wider planar
    footprint improves absolute conditioning a lot (see the
    covariance-tightens test below) but does not change *which* channels
    are weak: depth and orientation of a purely planar target are
    fundamentally coupled to its apparent size in the image, not to how
    many points make it up, so this signature survives even for the full
    array.

    Two checks:
    - translation variance along the camera's depth axis (z) is far larger
      than along the lateral axes (x, y) -- the classic "range is weak,
      lateral position is not" planar-target signature.
    - rotation variance is anisotropic: at least one rotational DOF is far
      less certain than the best-determined one. This is deliberately NOT
      pinned to a specific axis (e.g. asserting rz specifically is small):
      cv2's rvec Jacobian columns are exact partial derivatives of the
      Rodrigues *parameterization* at the solution, which only line up
      with intuitive "in-plane spin vs. out-of-plane tilt" axes for small
      rotations -- pinning the test to one axis label would be exactly the
      kind of brittle, view-dependent assertion to avoid. Anisotropy itself
      (some rotational mode is barely observable) is the honest, robust
      claim.
    """
    T_true = look_at_pose(EE_CAM_POS, target_pos=(0, 0, 0), up=(0, -1, 0))
    _, gt = render(K, DIST, IMAGE_SIZE, ee_target, T_true)
    marker_corners = _visible_gt_corners(gt)
    assert len(marker_corners) == len(ee_target.faces)

    T, covariance = solve_ee_pose(K, DIST, marker_corners, ee_object_points)

    assert T is not None
    assert covariance.shape == (6, 6)
    assert np.allclose(covariance, covariance.T)
    assert np.linalg.eigvalsh(covariance).min() > -1e-12

    diag = np.diag(covariance)
    lateral_var = max(diag[0], diag[1])
    depth_var = diag[2]
    rot_var = diag[3:6]

    assert depth_var > 10 * lateral_var, (
        f'depth variance {depth_var} not >>10x lateral variance {lateral_var}')
    assert rot_var.max() > 10 * rot_var.min(), (
        f'rotation covariance not anisotropic: {rot_var}')


def test_ee_covariance_tightens_with_more_markers_visible(ee_target, ee_object_points):
    """
    Design-verification test: one marker visible vs. the full array visible.

    This is §5 WP4's entire reason for building an array instead of keeping
    the single marker -- a wider baseline is better-conditioned -- and it
    falls out of the shared Jacobian-covariance machinery automatically,
    with no per-marker-count special-casing needed in solve_ee_pose()
    itself (see module docstring).
    """
    T_true = look_at_pose(EE_CAM_POS, target_pos=(0, 0, 0), up=(0, -1, 0))
    _, gt = render(K, DIST, IMAGE_SIZE, ee_target, T_true)
    all_corners = _visible_gt_corners(gt)
    assert len(all_corners) == len(ee_target.faces)

    one_id = next(iter(all_corners))
    one_marker_corners = {one_id: all_corners[one_id]}

    T_one, cov_one = solve_ee_pose(K, DIST, one_marker_corners, ee_object_points)
    T_all, cov_all = solve_ee_pose(K, DIST, all_corners, ee_object_points)

    assert T_one is not None and T_all is not None
    assert np.trace(cov_all) < np.trace(cov_one) / 10, (
        f'full-array covariance trace {np.trace(cov_all)} not >>10x tighter than '
        f'single-marker trace {np.trace(cov_one)}')


def test_ee_no_detection_returns_no_solve(ee_object_points):
    """§6.2 test 3 (WP4 variant): no array marker in detections -> (None, None)."""
    T, covariance = solve_ee_pose(K, DIST, {}, ee_object_points)
    assert T is None
    assert covariance is None

    # Also exercise the "some other marker visible, but none from the EE array" case.
    other_marker_corners = {9999: np.zeros((4, 2))}
    T, covariance = solve_ee_pose(K, DIST, other_marker_corners, ee_object_points)
    assert T is None
    assert covariance is None


def test_marker_corners_from_detections_feeds_solve_ee_pose(cfg, ee_target, ee_object_points):
    """
    End-to-end (still node-free) check that decoded detections solve correctly.

    A Detection3DArray with one entry per visible array marker, decoded via
    marker_corners_from_detections() (the same function the chassis section
    above tests directly), solves the same as feeding the raw ground-truth
    corners directly.
    """
    range_dictionary = cfg['range_dictionary']
    T_true = look_at_pose(EE_CAM_POS, target_pos=(0, 0, 0), up=(0, -1, 0))
    _, gt = render(K, DIST, IMAGE_SIZE, ee_target, T_true)
    visible = _visible_gt_corners(gt)
    assert len(visible) == len(ee_target.faces)

    detections = []
    for marker_id, corners in visible.items():
        det = Detection3D()
        det.id = f'{range_dictionary}:{marker_id}'
        results = []
        for idx, name in enumerate(CORNER_NAMES):
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis = ObjectHypothesis(class_id=name, score=0.0)
            hyp.pose.pose.position.x = float(corners[idx, 0])
            hyp.pose.pose.position.y = float(corners[idx, 1])
            results.append(hyp)
        det.results = results
        detections.append(det)

    msg = Detection3DArray()
    msg.detections = detections

    marker_corners = marker_corners_from_detections(msg, range_dictionary)
    T, covariance = solve_ee_pose(K, DIST, marker_corners, ee_object_points)

    assert T is not None
    assert np.linalg.norm(T[:3, 3] - T_true[:3, 3]) < 1e-3
