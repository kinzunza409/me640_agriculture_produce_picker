"""
§6.2 test 5, BA recovery: perturb known face poses, then check WP2 finds them.

Renders a cube with 1-2 faces perturbed away from the nominal (caliper-free)
design geometry via `testing.synth.nominal_cube_target`'s
`face_pose_perturbations` -- this perturbed target stands in for the real,
"rigid but not precise" (§2) physical cube: hot-glued, not machined, so its
true face poses differ slightly from `targets.yaml`'s nominal numbers.
Multi-frame observations are generated from several `look_at_pose` cameras
covering different yaws (simulating "spin in place", §8), and the resulting
per-frame corner correspondences are fed into `solve_constellation`, which
is seeded ONLY from the (wrong-by-construction) nominal geometry.

Per §6.2 row 5 ("assert WP2 recovers **them** [the perturbed poses] within
tolerance"), the assertion is that the solve recovers the KNOWN PERTURBED
geometry -- i.e. the actual physical cube that generated the images -- not
the nominal design values it was seeded from. That is the direct test of
the doc's claim that BA recovers accurate face geometry from a
rigid-but-imprecise cube: it must correct for physical misalignment the
solver is never told about, using only multi-view reprojection agreement.
"""

import pathlib

import numpy as np
from produce_picker_eval.calibrate_constellation import (
    CONSTELLATION_RMS_STOP_PX, main as calibrate_constellation_main,
    save_detections, solve_constellation)
from produce_picker_eval.contracts import load_targets, save_camera_info
import pytest
from scipy.spatial.transform import Rotation
from testing.synth import look_at_pose, nominal_cube_target, render

CONFIG_PATH = pathlib.Path(__file__).resolve().parent.parent / 'config' / 'targets.yaml'
K = np.array([[1370., 0., 960.], [0., 1370., 540.], [0., 0., 1.]])
DIST = np.zeros(5)
IMAGE_SIZE = (1920, 1080)


def _perturbation(euler_xyz_deg, translation_m):
    """Build a fixed, deterministic SE(3) perturbation (no randomness)."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('xyz', euler_xyz_deg, degrees=True).as_matrix()
    T[:3, 3] = translation_m
    return T


# Applied to the two faces that are not the BA's gauge-fixed 'front' face
# (only front/left/top exist -- REDUCED SCOPE, no right/back) -- a few
# degrees of rotation and a few millimetres of translation, about each
# face's own centroid (see nominal_cube_target's face_pose_perturbations).
_LEFT_PERTURBATION = _perturbation([3.0, -2.0, 4.0], [0.004, -0.003, 0.005])
_TOP_PERTURBATION = _perturbation([0.0, 0.0, 2.0], [-0.002, 0.006, -0.004])


@pytest.fixture
def cfg():
    return load_targets(CONFIG_PATH)


@pytest.fixture
def true_nominal_target(cfg):
    """Build the nominal design cube -- what the BA is (only) seeded from."""
    return nominal_cube_target(cfg)


@pytest.fixture
def perturbed_target(cfg):
    """Build the KNOWN-perturbed cube -- stands in for the real physical cube."""
    return nominal_cube_target(cfg, face_pose_perturbations={
        'left': _LEFT_PERTURBATION,
        'top': _TOP_PERTURBATION,
    })


def _spin_camera_poses(n_yaws=10, radius=0.55, height=0.35):
    """
    Cameras at `n_yaws` yaws around the cube, elevated and angled down.

    Mirrors the real capture geometry (§2/§8): fixed, elevated camera,
    robot/cube spins in place -- equivalently here, the camera orbits a
    stationary cube at a fixed elevation and varying yaw.
    """
    poses = []
    for k in range(n_yaws):
        yaw = 2.0 * np.pi * k / n_yaws
        # +Y (cube-local) is the 'top' face direction (_CUBE_FACE_BASIS), so
        # a positive height here elevates the camera toward it -- required
        # so the top face is ever visible (§2: it is what guarantees
        # non-coplanarity at every yaw, but only if elevation is right).
        cam_pos = (radius * np.cos(yaw), height, radius * np.sin(yaw))
        poses.append(look_at_pose(cam_pos, target_pos=(0, 0, 0), up=(0, -1, 0)))
    return poses


def _render_frames(target):
    """Render noise-free frames -> list[dict[marker_id -> (4,2) corners]]."""
    frames = []
    for T_cam_target in _spin_camera_poses():
        _, gt = render(K, DIST, IMAGE_SIZE, target, T_cam_target)
        frame = {
            marker_id: v['corners_img']
            for marker_id, v in gt.items() if v['visible']
        }
        if frame:
            frames.append(frame)
    return frames


def _normal(corners):
    v1 = corners[1] - corners[0]
    v2 = corners[3] - corners[0]
    n = np.cross(v2, v1)
    return n / np.linalg.norm(n)


def test_ba_recovers_perturbed_face_geometry(cfg, true_nominal_target, perturbed_target):
    """
    §6.2 test 5: BA recovers accurate face geometry despite a rigid, imprecise cube.

    Solve on observations generated from the PERTURBED cube (the stand-in
    for the real, physically-imprecise cube); assert the solved per-marker
    corners land close to that KNOWN PERTURBED geometry -- not the nominal
    design values the solve was only ever seeded from. §6.2 row 5: "assert
    WP2 recovers them [the perturbed poses] within tolerance."
    """
    frames = _render_frames(perturbed_target)
    assert len(frames) >= 8, 'need many spin frames for a well-posed BA'

    markers, rms, faces, per_face_rms = solve_constellation(
        frames, K, DIST, cfg['cube'], fixed_face='front', loss='soft_l1')

    assert rms < 0.05, f'noise-free synthetic input should reproject almost exactly, got {rms}'

    true_corners_by_id = {f.marker_id: f.corners_local for f in true_nominal_target.faces}
    perturbed_corners_by_id = {f.marker_id: f.corners_local for f in perturbed_target.faces}

    # Sanity: the perturbed faces really were displaced from nominal by more
    # than the recovery tolerance below, so this test is actually exercising
    # recovery and not trivially passing because the perturbation is tiny.
    for name in ('left', 'top'):
        marker_id = cfg['cube']['faces'][name]
        perturb_disp = np.linalg.norm(
            perturbed_corners_by_id[marker_id] - true_corners_by_id[marker_id], axis=1)
        assert perturb_disp.max() > 2e-3

    # Sub-millimetre recovery of the KNOWN PERTURBED (actual physical)
    # geometry -- given noise-free synthetic input, seeded only from the
    # (wrong) nominal design values.
    max_pos_err_m = 0.0
    for marker_id, solved in markers.items():
        perturbed_corners = perturbed_corners_by_id[marker_id]
        err = np.linalg.norm(solved - perturbed_corners, axis=1)
        max_pos_err_m = max(max_pos_err_m, float(err.max()))
    assert max_pos_err_m < 5e-4, (
        f'BA should recover known perturbed geometry to sub-mm, got {max_pos_err_m} m')

    # Attitude recovery: compare each face's normal direction to the known
    # perturbed (ground-truth) normal, well under a degree.
    for name in ('left', 'top'):
        marker_id = cfg['cube']['faces'][name]
        solved = markers[marker_id]
        perturbed_corners = perturbed_corners_by_id[marker_id]

        cos_angle = np.clip(np.dot(_normal(solved), _normal(perturbed_corners)), -1.0, 1.0)
        angle_deg = np.degrees(np.arccos(cos_angle))
        assert angle_deg < 0.1, f'face {name} normal off by {angle_deg} deg'

    assert 'front' in faces
    assert per_face_rms  # non-empty, one entry per observed face


class TestConstellationQualityGate:
    """
    §3.3: calibrate_constellation.py main() must refuse to write bad output.

    Covers both hard-block conditions (never-observed face, RMS over
    CONSTELLATION_RMS_STOP_PX) and confirms a good solve is not
    false-positive blocked. Bad-RMS scenario reuses the same perturbed-cube
    render as test_ba_recovers_perturbed_face_geometry with corner noise
    added (sigma=4px -> rms~4.6px, confirmed offline, comfortably over the
    2.0px stop line and not marginal).
    """

    BAD_CORNER_NOISE_SIGMA_PX = 4.0

    def _write_inputs(self, tmp_path, frames):
        detections_path = tmp_path / 'detections.json'
        save_detections(detections_path, frames)
        camera_info_npz = tmp_path / 'camera_info.npz'
        save_camera_info(tmp_path / 'camera_info.yaml', camera_info_npz, K, DIST, IMAGE_SIZE)
        return detections_path, camera_info_npz

    def _argv(self, tmp_path, detections_path, camera_info_npz, extra=()):
        return [
            '--targets', str(CONFIG_PATH),
            '--detections', str(detections_path),
            '--camera-info', str(camera_info_npz),
            '--out', str(tmp_path / 'constellation.yaml'),
            *extra,
        ]

    def test_never_observed_face_blocks_output(self, tmp_path, perturbed_target):
        frames = _render_frames(perturbed_target)
        # Drop every detection of the 'top' face (marker id 4) to simulate a
        # face that was never in frame for the whole session.
        frames = [{mid: c for mid, c in f.items() if mid != 4} for f in frames]
        detections_path, camera_info_npz = self._write_inputs(tmp_path, frames)
        argv = self._argv(tmp_path, detections_path, camera_info_npz)

        with pytest.raises(SystemExit):
            calibrate_constellation_main(argv)

        assert not (tmp_path / 'constellation.yaml').exists()

    def test_never_observed_face_override_writes_output(self, tmp_path, perturbed_target):
        frames = _render_frames(perturbed_target)
        frames = [{mid: c for mid, c in f.items() if mid != 4} for f in frames]
        detections_path, camera_info_npz = self._write_inputs(tmp_path, frames)
        argv = self._argv(
            tmp_path, detections_path, camera_info_npz, extra=['--allow-bad-constellation'])

        calibrate_constellation_main(argv)  # must not raise

        assert (tmp_path / 'constellation.yaml').exists()

    def test_bad_rms_blocks_output(self, tmp_path, perturbed_target):
        rng = np.random.default_rng(7)
        frames = _render_frames(perturbed_target)
        frames = [
            {mid: c + rng.normal(0, self.BAD_CORNER_NOISE_SIGMA_PX, c.shape)
             for mid, c in f.items()}
            for f in frames
        ]
        detections_path, camera_info_npz = self._write_inputs(tmp_path, frames)
        argv = self._argv(tmp_path, detections_path, camera_info_npz)

        with pytest.raises(SystemExit):
            calibrate_constellation_main(argv)

        assert not (tmp_path / 'constellation.yaml').exists()

    def test_allow_bad_rms_override_writes_output(self, tmp_path, perturbed_target):
        rng = np.random.default_rng(7)
        frames = _render_frames(perturbed_target)
        frames = [
            {mid: c + rng.normal(0, self.BAD_CORNER_NOISE_SIGMA_PX, c.shape)
             for mid, c in f.items()}
            for f in frames
        ]
        detections_path, camera_info_npz = self._write_inputs(tmp_path, frames)
        argv = self._argv(
            tmp_path, detections_path, camera_info_npz, extra=['--allow-bad-constellation'])

        calibrate_constellation_main(argv)  # must not raise

        assert (tmp_path / 'constellation.yaml').exists()

    def test_good_solve_writes_output_no_false_positive_block(self, tmp_path, perturbed_target):
        frames = _render_frames(perturbed_target)
        detections_path, camera_info_npz = self._write_inputs(tmp_path, frames)
        argv = self._argv(tmp_path, detections_path, camera_info_npz)

        calibrate_constellation_main(argv)  # must not raise -- good solve, no false block

        assert (tmp_path / 'constellation.yaml').exists()

    def test_constellation_rms_stop_px_is_documented_value(self):
        """Sanity check the gate targets the value justified in the module docstring."""
        assert CONSTELLATION_RMS_STOP_PX == 2.0
