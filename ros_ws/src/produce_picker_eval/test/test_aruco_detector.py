"""
§6.2-style tests for aruco_detector.py's plain detection function.

Renders synthetic views with testing/synth.py (exact ground truth by
construction) and checks that detect_markers() recovers the right marker
IDs and corners to within a small pixel tolerance. No rclpy Node is spun --
per §5 WP3, the detection logic is factored into a plain function precisely
so it is unit-testable this way.
"""

import pathlib

import numpy as np
from produce_picker_eval.aruco_detector import (
    build_marker_length_map,
    detect_markers,
    ee_grid_marker_ids,
)
from produce_picker_eval.contracts import load_targets
import pytest
from testing.synth import look_at_pose, nominal_cube_target, render

CONFIG_PATH = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'targets.yaml'
K = np.array([[1370., 0., 960.], [0., 1370., 540.], [0., 0., 1.]])
DIST = np.zeros(5)
IMAGE_SIZE = (1920, 1080)

# Sub-pixel corner-refinement/warp-interpolation error observed on rendered
# (not real-camera) images is a fraction of a pixel to a few pixels -- see
# testing/synth.py's warpPerspective-based compositing. Generous but still
# tight enough to catch a broken detector.
CORNER_TOL_PX = 6.0


@pytest.fixture
def cfg():
    return load_targets(CONFIG_PATH)


@pytest.fixture
def cube_target(cfg):
    return nominal_cube_target(cfg)


def test_detect_markers_multi_face_recovers_ids_and_corners(cfg, cube_target):
    """Oblique multi-face view: all visible marker IDs and corners recovered."""
    T = look_at_pose((-1.2, 1.6, 2.0), target_pos=(0, 0, 0), up=(0, -1, 0))
    img, gt = render(K, DIST, IMAGE_SIZE, cube_target, T)

    found = detect_markers(img, K, DIST, cfg['range_dictionary'])

    visible_ids = {mid for mid, v in gt.items() if v['visible']}
    assert len(visible_ids) >= 2, 'need >=2 visible faces for a meaningful test'
    assert set(found) == visible_ids

    for marker_id, corners in found.items():
        gt_corners = gt[marker_id]['corners_img']
        err = np.linalg.norm(corners - gt_corners, axis=1)
        assert err.max() < CORNER_TOL_PX, f'marker {marker_id}: corner error {err}'


def test_detect_markers_single_face_head_on(cfg, cube_target):
    """Near-axial view: exactly the front face is detected (§2's single-face case)."""
    T = look_at_pose((-0.05, 0.03, 2.0), target_pos=(0, 0, 0), up=(0, -1, 0))
    img, gt = render(K, DIST, IMAGE_SIZE, cube_target, T)

    found = detect_markers(img, K, DIST, cfg['range_dictionary'])

    front_id = cfg['cube']['faces']['front']
    assert set(found) == {front_id}
    err = np.linalg.norm(found[front_id] - gt[front_id]['corners_img'], axis=1)
    assert err.max() < CORNER_TOL_PX


def test_detect_markers_wrong_dictionary_finds_nothing(cfg, cube_target):
    """The board dictionary pass on a range-dictionary-only image finds nothing."""
    T = look_at_pose((-1.2, 1.6, 2.0), target_pos=(0, 0, 0), up=(0, -1, 0))
    img, _ = render(K, DIST, IMAGE_SIZE, cube_target, T)

    found = detect_markers(img, K, DIST, cfg['board_dictionary'])

    assert found == {}


def test_detect_markers_empty_image_finds_nothing(cfg):
    blank = np.full((IMAGE_SIZE[1], IMAGE_SIZE[0]), 200, dtype=np.uint8)
    found = detect_markers(blank, K, DIST, cfg['range_dictionary'])
    assert found == {}


def test_build_marker_length_map(cfg):
    lengths = build_marker_length_map(cfg)
    for marker_id in cfg['cube']['faces'].values():
        assert lengths[marker_id] == pytest.approx(cfg['cube']['marker_length_m'])
    for marker_id in ee_grid_marker_ids(cfg['ee_tag']):
        assert lengths[marker_id] == pytest.approx(cfg['ee_tag']['marker_length_m'])
