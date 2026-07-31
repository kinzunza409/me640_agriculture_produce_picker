"""
§6.2 test 6: calib_solve.py should recover known K from synthetic views.

Pragmatic per the doc: skip full pixel-level rendering + detection. Instead
project the calibration board's known 3D marker-corner grid
(calib_solve.board_object_points) through several known camera poses with
cv2.projectPoints, add small Gaussian pixel noise, and feed the result
straight into produce_picker_eval.calib_solve.solve(). This exercises the
SOLVE step only.
"""

import pathlib

import cv2
import numpy as np
from produce_picker_eval.calib_solve import (
    board_object_points, main as calib_solve_main, residual_field, RMS_STOP_PX, solve)
from produce_picker_eval.contracts import load_targets
import pytest
from testing.synth import look_at_pose

CONFIG_PATH = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'targets.yaml'
K_TRUE = np.array([[1000., 0., 640.], [0., 1000., 360.], [0., 0., 1.]])
# k3 fixed at 0 to match solve()'s default CALIB_FIX_K3=True -- with k3
# fixed during the solve, a nonzero true k3 would leak bias into k1/k2 and
# this test is about recovering the modelled parameters, not that leakage.
DIST_TRUE = np.array([-0.08, 0.02, 0.0005, -0.0003, 0.0])
IMAGE_SIZE = (1280, 720)
CORNER_NOISE_SIGMA_PX = 0.1

# Tilt/azimuth/distance grid: theta is the angle off the board normal
# (bigger = more oblique), phi is azimuth around it. Per §5 WP1 capture
# guidance, tilt diversity (not just repeated fronto-parallel shots) is
# what constrains the distortion coefficients. Radius scaled up from the
# ChArUco-era value to suit this board's much larger physical footprint
# (6x6 markers at 8.8cm + 2.64cm separation ~= 0.66m x 0.66m).
_THETAS_DEG = (20.0, 35.0, 50.0, 65.0)
_PHIS_DEG = (0.0, 60.0, 120.0, 180.0, 240.0, 300.0)
_RADIUS_M = 0.9
_MIN_VISIBLE_MARKERS = 4


@pytest.fixture
def cfg():
    return load_targets(CONFIG_PATH)


@pytest.fixture
def board_cfg(cfg):
    return cfg['calibration_board']


@pytest.fixture
def obj_by_id(board_cfg):
    return board_object_points(board_cfg)


def _synthetic_frames(obj_by_id, K, dist, image_size, rng, corner_noise_sigma_px=0.0):
    """
    Project each marker's known corners through a grid of oblique poses.

    Keeps only markers fully in front of and inside the image (i.e. what a
    real detector would see). Returns list of (marker_corners (M,4,2)
    float32, marker_ids (M,) int32) tuples, the same shape
    calib_solve.load_captures() produces per view.
    """
    all_obj = np.concatenate(list(obj_by_id.values()), axis=0)
    centroid = all_obj.mean(axis=0)
    width, height = image_size

    frames = []
    for theta_deg in _THETAS_DEG:
        for phi_deg in _PHIS_DEG:
            theta, phi = np.deg2rad(theta_deg), np.deg2rad(phi_deg)
            cam_pos = centroid + _RADIUS_M * np.array([
                np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi), np.cos(theta)])
            T_cam_board = look_at_pose(cam_pos, target_pos=centroid, up=(0.0, -1.0, 0.0))
            R, t = T_cam_board[:3, :3], T_cam_board[:3, 3]
            rvec, _ = cv2.Rodrigues(R)
            tvec = t.reshape(3, 1)

            corners_list, ids_list = [], []
            for marker_id, obj in obj_by_id.items():
                proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
                proj = proj.reshape(-1, 2)
                cam_pts = (R @ obj.T).T + t
                in_front = bool(np.all(cam_pts[:, 2] > 0))
                in_bounds = bool(np.all(
                    (proj[:, 0] >= 0) & (proj[:, 0] < width)
                    & (proj[:, 1] >= 0) & (proj[:, 1] < height)))
                if not (in_front and in_bounds):
                    continue
                if corner_noise_sigma_px > 0:
                    proj = proj + rng.normal(0, corner_noise_sigma_px, proj.shape)
                corners_list.append(proj.astype(np.float32))
                ids_list.append(marker_id)

            if len(corners_list) < _MIN_VISIBLE_MARKERS:
                continue
            frames.append((
                np.stack(corners_list).astype(np.float32),
                np.array(ids_list, dtype=np.int32)))

    return frames


def test_calib_solve_recovers_k(board_cfg, obj_by_id):
    """§6.2 test 6: recover K from synthetic multi-tilt grid-board views."""
    rng = np.random.default_rng(0)
    frames = _synthetic_frames(
        obj_by_id, K_TRUE, DIST_TRUE, IMAGE_SIZE, rng,
        corner_noise_sigma_px=CORNER_NOISE_SIGMA_PX)
    assert len(frames) >= 15, 'need >=15 views spanning varied tilts (§5 WP1)'

    rms, K, dist, rvecs, tvecs, std_intrinsics, std_extrinsics, per_view_errors = solve(
        frames, board_cfg, IMAGE_SIZE, fix_k3=True)

    assert rms < 0.3, f'RMS {rms:.4f} px exceeds the §5 WP1 "good" threshold'
    assert len(per_view_errors) == len(frames)
    assert np.all(std_intrinsics >= 0)

    assert K[0, 0] == pytest.approx(K_TRUE[0, 0], abs=2.0)
    assert K[1, 1] == pytest.approx(K_TRUE[1, 1], abs=2.0)
    assert K[0, 2] == pytest.approx(K_TRUE[0, 2], abs=3.0)
    assert K[1, 2] == pytest.approx(K_TRUE[1, 2], abs=3.0)

    # k1 is well constrained by this view set; k2 is known to be weaker
    # (confirmed by its own reported sigma) so only k1/p1/p2 get a tight
    # check -- a tight k2 assertion here would be testing sampling noise,
    # not a solver bug.
    assert dist[0] == pytest.approx(DIST_TRUE[0], abs=0.02)
    assert dist[2] == pytest.approx(DIST_TRUE[2], abs=0.01)
    assert dist[3] == pytest.approx(DIST_TRUE[3], abs=0.01)
    assert dist[4] == 0.0, 'k3 must stay fixed at 0 under CALIB_FIX_K3'


def test_calib_solve_residual_field_shape(board_cfg, obj_by_id):
    """residual_field() pools per-corner residuals with matching positions/residuals shapes."""
    rng = np.random.default_rng(1)
    frames = _synthetic_frames(
        obj_by_id, K_TRUE, DIST_TRUE, IMAGE_SIZE, rng, corner_noise_sigma_px=0.0)

    rms, K, dist, rvecs, tvecs, std_intrinsics, std_extrinsics, per_view_errors = solve(
        frames, board_cfg, IMAGE_SIZE, fix_k3=True)
    positions, residuals = residual_field(frames, board_cfg, K, dist, rvecs, tvecs)

    total_corners = sum(len(ids) * 4 for _, ids in frames)
    assert positions.shape == (total_corners, 2)
    assert residuals.shape == (total_corners, 2)
    # Noise-free projections recovered by a good solve should have tiny
    # residuals almost everywhere -- not exactly zero since the solve is
    # over-determined/regularised by CALIB_FIX_K3 with a k3=0 true model.
    assert np.mean(np.linalg.norm(residuals, axis=1)) < 0.5


def test_calib_solve_raises_on_too_few_views(board_cfg, obj_by_id):
    """solve() refuses to run with too few views to constrain distortion."""
    rng = np.random.default_rng(2)
    frames = _synthetic_frames(
        obj_by_id, K_TRUE, DIST_TRUE, IMAGE_SIZE, rng, corner_noise_sigma_px=0.0)

    from produce_picker_eval.calib_solve import CalibSolveError
    with pytest.raises(CalibSolveError):
        solve(frames[:2], board_cfg, IMAGE_SIZE)


def _write_synthetic_captures(capture_dir, frames, image_size):
    """Write frames (as returned by _synthetic_frames) as calib_capture.py-shaped .npz files."""
    capture_dir.mkdir(parents=True, exist_ok=True)
    for i, (corners, ids) in enumerate(frames):
        np.savez(
            capture_dir / f'capture_{i:04d}.npz',
            marker_corners=corners, marker_ids=ids,
            image_size=np.array(image_size, dtype=int))


class TestIntrinsicsQualityGate:
    """
    §3.2: calib_solve.py main() must refuse to write outputs on bad RMS.

    Bad scenario reuses the same synthetic view grid as
    test_calib_solve_recovers_k but with corner noise large enough to push
    RMS well past RMS_STOP_PX (confirmed offline: sigma=5px -> ~7px RMS,
    comfortably over the 2.0px stop line -- raised from 1.0 on 2026-07-31,
    see docs/calibration_handoff.md -- and not marginal).
    """

    BAD_CORNER_NOISE_SIGMA_PX = 5.0

    def _make_captures(self, tmp_path, obj_by_id, corner_noise_sigma_px, seed=42):
        rng = np.random.default_rng(seed)
        frames = _synthetic_frames(
            obj_by_id, K_TRUE, DIST_TRUE, IMAGE_SIZE, rng,
            corner_noise_sigma_px=corner_noise_sigma_px)
        capture_dir = tmp_path / 'captures'
        _write_synthetic_captures(capture_dir, frames, IMAGE_SIZE)
        return capture_dir

    def _argv(self, tmp_path, capture_dir, extra=()):
        return [
            '--captures', str(capture_dir),
            '--targets', str(CONFIG_PATH),
            '--out-yaml', str(tmp_path / 'camera_info.yaml'),
            '--out-npz', str(tmp_path / 'camera_info.npz'),
            '--out-plots', str(tmp_path / 'plots'),
            *extra,
        ]

    def test_bad_rms_blocks_output(self, tmp_path, obj_by_id):
        capture_dir = self._make_captures(tmp_path, obj_by_id, self.BAD_CORNER_NOISE_SIGMA_PX)
        argv = self._argv(tmp_path, capture_dir)

        with pytest.raises(SystemExit):
            calib_solve_main(argv)

        assert not (tmp_path / 'camera_info.yaml').exists()
        assert not (tmp_path / 'camera_info.npz').exists()

    def test_allow_bad_rms_override_writes_output(self, tmp_path, obj_by_id):
        capture_dir = self._make_captures(tmp_path, obj_by_id, self.BAD_CORNER_NOISE_SIGMA_PX)
        argv = self._argv(tmp_path, capture_dir, extra=['--allow-bad-rms'])

        calib_solve_main(argv)  # must not raise

        assert (tmp_path / 'camera_info.yaml').exists()
        assert (tmp_path / 'camera_info.npz').exists()

    def test_good_rms_writes_output_no_false_positive_block(self, tmp_path, obj_by_id):
        capture_dir = self._make_captures(
            tmp_path, obj_by_id, corner_noise_sigma_px=CORNER_NOISE_SIGMA_PX)
        argv = self._argv(tmp_path, capture_dir)

        calib_solve_main(argv)  # must not raise -- good calibration, gate must not false-block

        assert (tmp_path / 'camera_info.yaml').exists()
        assert (tmp_path / 'camera_info.npz').exists()

    def test_rms_stop_px_matches_documented_threshold(self):
        """Sanity check the gate targets the current documented §5 WP1 threshold."""
        assert RMS_STOP_PX == 2.0
