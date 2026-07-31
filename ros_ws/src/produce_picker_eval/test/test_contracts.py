"""§6.2 test 8: every §4 contract schema is stable under write -> read -> write."""

import pathlib

import numpy as np
from produce_picker_eval.contracts import (
    ConstellationError,
    load_camera_info,
    load_camera_info_npz,
    load_constellation,
    load_focus_absolute,
    load_targets,
    save_camera_info,
    save_constellation,
    save_targets,
    TargetsError,
)
import pytest


@pytest.fixture
def targets_path():
    return pathlib.Path(__file__).resolve().parent.parent / 'config' / 'targets.yaml'


def test_targets_round_trip(targets_path, tmp_path):
    data = load_targets(targets_path)
    out = tmp_path / 'targets.yaml'
    save_targets(out, data)
    reloaded = load_targets(out)
    assert reloaded == data

    out2 = tmp_path / 'targets2.yaml'
    save_targets(out2, reloaded)
    assert load_targets(out2) == data


def test_targets_rejects_duplicate_ids(tmp_path):
    data = {
        'range_dictionary': 'DICT_4X4_250',
        'board_dictionary': 'DICT_5X5_100',
        'cube': {
            'edge_m': 0.15, 'marker_length_m': 0.11, 'sheet_m': 0.15,
            'faces': {'front': 0, 'left': 1}},
        'ee_tag': {  # 1x1 grid at id 1 -- collides with cube 'left'
            'type': 'grid_array', 'markers_x': 1, 'markers_y': 1,
            'marker_length_m': 0.07, 'marker_separation_m': 0.007, 'first_marker_id': 1},
        'calibration_board': {
            'type': 'charuco', 'squares_x': 7, 'squares_y': 9,
            'square_length_m': 0.026, 'marker_length_m': 0.019},
    }
    with pytest.raises(TargetsError):
        save_targets(tmp_path / 'bad.yaml', data)


def test_camera_info_round_trip(tmp_path):
    K = np.array([
        [1370.0, 0.0, 960.0],
        [0.0, 1370.0, 540.0],
        [0.0, 0.0, 1.0]])
    dist = np.array([-0.1, 0.05, 0.0001, -0.0002, 0.01])
    image_size = (1920, 1080)

    yaml_path = tmp_path / 'camera_info.yaml'
    npz_path = tmp_path / 'camera_info.npz'
    save_camera_info(yaml_path, npz_path, K, dist, image_size)

    K2, dist2, size2 = load_camera_info(yaml_path)
    assert np.allclose(K, K2)
    assert np.allclose(dist, dist2)
    assert tuple(size2) == image_size

    K3, dist3, size3 = load_camera_info_npz(npz_path)
    assert np.allclose(K, K3)
    assert np.allclose(dist, dist3)
    assert tuple(size3) == image_size


def test_constellation_round_trip(tmp_path):
    markers = {
        0: [[-0.055, 0.055, 0.075], [0.055, 0.055, 0.075],
            [0.055, -0.055, 0.075], [-0.055, -0.055, 0.075]],
        1: [[-0.075, 0.055, 0.055], [-0.075, 0.055, -0.055],
            [-0.075, -0.055, -0.055], [-0.075, -0.055, 0.055]],
    }
    path = tmp_path / 'constellation.yaml'
    save_constellation(
        path, markers, rms_reprojection_px=0.42,
        faces={'front': {'marker_id': 0}}, solved_at='2026-07-30T00:00:00+00:00')

    data = load_constellation(path)
    assert data['rms_reprojection_px'] == pytest.approx(0.42)
    assert data['solved_at'] == '2026-07-30T00:00:00+00:00'
    assert set(data['markers'].keys()) == {0, 1}
    assert np.allclose(data['markers'][0], markers[0])
    assert data['faces']['front']['marker_id'] == 0

    path2 = tmp_path / 'constellation2.yaml'
    save_constellation(
        path2, data['markers'], data['rms_reprojection_px'],
        faces=data.get('faces'), frame_id=data['frame_id'],
        solved_at=data['solved_at'])
    reloaded = load_constellation(path2)
    assert reloaded['frame_id'] == data['frame_id']
    assert reloaded['solved_at'] == data['solved_at']
    assert reloaded['rms_reprojection_px'] == pytest.approx(data['rms_reprojection_px'])
    assert reloaded['faces'] == data['faces']
    assert set(reloaded['markers']) == set(data['markers'])
    for mid in data['markers']:
        assert np.allclose(reloaded['markers'][mid], data['markers'][mid])


def test_focus_absolute_round_trip(tmp_path):
    """
    §3.4: focus_absolute must round-trip through save_camera_info/load_focus_absolute.

    Guards the calib_capture.py -> calib_solve.py -> contracts chain that
    lets launch files auto-relock focus to match a calibration -- easy to
    silently break while restructuring calib_solve.py's main() for the §3.2
    RMS gate (e.g. short-circuiting past the save_camera_info call).
    """
    K = np.array([[1370.0, 0.0, 960.0], [0.0, 1370.0, 540.0], [0.0, 0.0, 1.0]])
    dist = np.array([-0.1, 0.05, 0.0001, -0.0002, 0.01])
    image_size = (1920, 1080)

    yaml_path = tmp_path / 'camera_info.yaml'
    npz_path = tmp_path / 'camera_info.npz'
    save_camera_info(yaml_path, npz_path, K, dist, image_size, focus_absolute=42)

    assert load_focus_absolute(npz_path) == 42

    with open(yaml_path) as f:
        yaml_text = f.read()
    assert 'focus_absolute' not in yaml_text, (
        'focus_absolute must stay out of camera_info.yaml -- camera_info_manager requires a '
        'strict sensor_msgs/CameraInfo-shaped YAML')


def test_focus_absolute_none_round_trips_to_none(tmp_path):
    """The "operator forgot --focus-absolute" case must round-trip to None, not crash."""
    K = np.array([[1370.0, 0.0, 960.0], [0.0, 1370.0, 540.0], [0.0, 0.0, 1.0]])
    dist = np.array([-0.1, 0.05, 0.0001, -0.0002, 0.01])
    image_size = (1920, 1080)

    yaml_path = tmp_path / 'camera_info.yaml'
    npz_path = tmp_path / 'camera_info.npz'
    save_camera_info(yaml_path, npz_path, K, dist, image_size, focus_absolute=None)

    assert load_focus_absolute(npz_path) is None


def test_constellation_rejects_bad_corner_shape(tmp_path):
    with pytest.raises(ConstellationError):
        save_constellation(
            tmp_path / 'bad.yaml',
            {0: [[0, 0, 0], [1, 0, 0]]},  # only 2 corners
            rms_reprojection_px=0.1)
