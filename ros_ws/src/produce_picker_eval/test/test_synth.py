"""
§6.2 tests that only need testing/synth.py itself, not a WP-specific node.

These land in Phase 1 alongside the renderer: #1 round-trip, #3
coplanar-vs-non-coplanar flip ambiguity (the core design claim of §2), #4
occlusion / graceful degradation.
"""

import pathlib

import cv2
import numpy as np
from produce_picker_eval.aruco_detector import ee_grid_object_points
from produce_picker_eval.contracts import load_targets
import pytest
from testing.synth import ee_grid_target, look_at_pose, nominal_cube_target, render

CONFIG_PATH = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'targets.yaml'
K = np.array([[1370., 0., 960.], [0., 1370., 540.], [0., 0., 1.]])
DIST = np.zeros(5)
IMAGE_SIZE = (1920, 1080)


@pytest.fixture
def cfg():
    return load_targets(CONFIG_PATH)


@pytest.fixture
def cube_target(cfg):
    return nominal_cube_target(cfg)


def _multi_face_view(cube_target):
    """Return a camera pose that sees >=2 non-coplanar faces (front/left/top)."""
    return look_at_pose((-1.2, 1.6, 2.0), target_pos=(0, 0, 0), up=(0, -1, 0))


def test_round_trip_noise_free(cube_target):
    """§6.2 test 1: recovered pose within 1e-3 m / 1e-3 rad."""
    T_true = _multi_face_view(cube_target)
    img, gt = render(K, DIST, IMAGE_SIZE, cube_target, T_true)

    obj_pts, img_pts = [], []
    for face in cube_target.faces:
        v = gt[face.marker_id]
        if v['visible']:
            obj_pts.append(face.corners_local)
            img_pts.append(v['corners_img'])
    assert len(obj_pts) >= 2, 'need >=2 faces for a well-posed test'
    obj_pts = np.concatenate(obj_pts, axis=0)
    img_pts = np.concatenate(img_pts, axis=0)

    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, DIST, flags=cv2.SOLVEPNP_ITERATIVE)
    assert ok
    R, _ = cv2.Rodrigues(rvec)

    rot_err = np.linalg.norm(R - T_true[:3, :3])
    trans_err = np.linalg.norm(tvec.ravel() - T_true[:3, 3])
    assert rot_err < 1e-3
    assert trans_err < 1e-3
    assert img.dtype == np.uint8
    assert img.shape == (IMAGE_SIZE[1], IMAGE_SIZE[0])


def test_coplanar_flip_ambiguity_appears(cfg, cube_target):
    """
    §6.2 test 3 (coplanar half).

    A single planar face alone gives two near-equally-good PnP solutions
    (the flip ambiguity).
    """
    T_true = _multi_face_view(cube_target)
    _, gt = render(K, DIST, IMAGE_SIZE, cube_target, T_true)

    front = cube_target.face_by_id(cfg['cube']['faces']['front'])
    centroid = front.corners_local.mean(axis=0)
    obj0 = (front.corners_local - centroid).reshape(-1, 1, 3)
    img_pts = gt[front.marker_id]['corners_img'].reshape(-1, 1, 2)

    ok, rvecs, tvecs, errs = cv2.solvePnPGeneric(
        obj0, img_pts, K, DIST, flags=cv2.SOLVEPNP_IPPE)
    assert ok == 2, 'a single planar face should yield exactly 2 IPPE solutions'
    errs = errs.ravel()
    # Ambiguous: both solutions fit the single face to within a fraction of
    # a pixel of each other -- neither is distinguishable as "the" answer
    # from this face alone.
    assert max(errs) < 1.0


def test_noncoplanar_flip_ambiguity_disappears(cfg, cube_target):
    """
    §6.2 test 3 (non-coplanar half).

    The same flip candidate, checked against a second, non-coplanar face,
    is no longer ambiguous -- one candidate blows up while the true one
    stays near zero. This is the direct test of §2's core design claim:
    non-coplanarity breaks the planar flip ambiguity structurally.
    """
    T_true = _multi_face_view(cube_target)
    _, gt = render(K, DIST, IMAGE_SIZE, cube_target, T_true)

    front = cube_target.face_by_id(cfg['cube']['faces']['front'])
    top = cube_target.face_by_id(cfg['cube']['faces']['top'])
    left = cube_target.face_by_id(cfg['cube']['faces']['left'])
    assert gt[top.marker_id]['visible'] and gt[left.marker_id]['visible'], \
        'test camera pose must see >=1 non-coplanar face besides front'

    centroid = front.corners_local.mean(axis=0)
    obj0 = (front.corners_local - centroid).reshape(-1, 1, 3)
    img_pts = gt[front.marker_id]['corners_img'].reshape(-1, 1, 2)
    ok, rvecs, tvecs, errs = cv2.solvePnPGeneric(
        obj0, img_pts, K, DIST, flags=cv2.SOLVEPNP_IPPE)
    assert ok == 2

    cross_face_errs = []
    for i in range(2):
        pts = []
        for face in (top, left):
            v = gt[face.marker_id]
            if not v['visible']:
                continue
            proj, _ = cv2.projectPoints(
                face.corners_local - centroid, rvecs[i], tvecs[i], K, DIST)
            pts.append(np.linalg.norm(proj.reshape(-1, 2) - v['corners_img'], axis=1))
        cross_face_errs.append(np.concatenate(pts).mean())

    # The true candidate stays near-zero on the other faces; the flip
    # candidate, which only matched the front face, blows up on them.
    assert min(cross_face_errs) < 1.0
    assert max(cross_face_errs) > 10.0


def test_occlusion_graceful_degradation(cfg, cube_target):
    """
    §6.2 test 4: visible-face count degrades gracefully, not catastrophically.

    As the camera moves from a near-axial single-face view to an oblique
    multi-face view, the visible-face count should increase, never jump
    straight to zero while the target is in front of the camera.
    """
    face_ids = [
        cube_target.face_by_id(mid).marker_id
        for mid in cfg['cube']['faces'].values()]

    # Near-axial, straight-on view: only the front face should be visible
    # (the doc's "single planar face" risk case, §2).
    T_head_on = look_at_pose((-0.05, 0.03, 2.0), target_pos=(0, 0, 0), up=(0, -1, 0))
    _, gt_head_on = render(K, DIST, IMAGE_SIZE, cube_target, T_head_on)
    n_head_on = sum(1 for mid in face_ids if gt_head_on[mid]['visible'])

    # Oblique view: should see more faces (front + top + left).
    T_oblique = _multi_face_view(cube_target)
    _, gt_oblique = render(K, DIST, IMAGE_SIZE, cube_target, T_oblique)
    n_oblique = sum(1 for mid in face_ids if gt_oblique[mid]['visible'])

    assert n_head_on == 1
    assert n_oblique >= 2
    assert n_oblique > n_head_on


def test_ee_grid_target_matches_ee_grid_object_points(cfg):
    """
    WP4: ee_grid_target()'s per-marker corners_local must match ee_grid_object_points().

    ground_truth_pose_node.solve_ee_pose() uses ee_grid_object_points() as
    its PnP object points, so the two independently-computed conventions
    (see ee_grid_target()'s docstring on why it's independent, not imported)
    must agree exactly -- the cross-check ee_grid_target() itself asks for.
    """
    ee = cfg['ee_tag']
    target = ee_grid_target(ee, cfg['range_dictionary'])
    expected = ee_grid_object_points(ee)

    assert len(target.faces) == ee['markers_x'] * ee['markers_y']
    assert {face.marker_id for face in target.faces} == set(expected)
    for face in target.faces:
        assert np.allclose(face.corners_local, expected[face.marker_id])


def test_ee_grid_target_visible_and_culled(cfg):
    """
    WP4 visible/culled round trip for ee_grid_target().

    Mirrors test_occlusion_graceful_degradation's back-face-culling check
    above: an oblique front view sees every marker in the array (it's one
    plane, so all-or-nothing) with correctly projected corners
    (round-tripped through solvePnP per-marker); viewing from behind the
    array's plane culls all of them via the same facing<=0 mechanism.
    """
    ee = cfg['ee_tag']
    target = ee_grid_target(ee, cfg['range_dictionary'])
    all_ids = {face.marker_id for face in target.faces}

    T_front = look_at_pose((0.3, 0.3, 1.0), target_pos=(0, 0, 0), up=(0, -1, 0))
    img, gt = render(K, DIST, IMAGE_SIZE, target, T_front)
    assert img.dtype == np.uint8
    assert {mid for mid, v in gt.items() if v['visible']} == all_ids

    for face in target.faces:
        obj_pts = face.corners_local
        img_pts = gt[face.marker_id]['corners_img']
        ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, DIST, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        assert ok
        R, _ = cv2.Rodrigues(rvec)
        assert np.linalg.norm(R - T_front[:3, :3]) < 1e-3
        assert np.linalg.norm(tvec.ravel() - T_front[:3, 3]) < 1e-3

    T_behind = look_at_pose((0.0, 0.0, -1.0), target_pos=(0, 0, 0), up=(0, -1, 0))
    _, gt_behind = render(K, DIST, IMAGE_SIZE, target, T_behind)
    assert not any(v['visible'] for v in gt_behind.values())
