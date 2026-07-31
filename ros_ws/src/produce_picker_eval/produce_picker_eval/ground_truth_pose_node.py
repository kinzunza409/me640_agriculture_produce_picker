"""
Ground-truth pose node -- Detection3DArray -> chassis pose + EE pose.

**Single node by explicit design decision, not an oversight**: an earlier
version of this package split chassis tracking (WP3, §5) and EE tag tracking
(WP4, §5) into two separate ROS nodes (`chassis_pose_node.py`,
`ee_pose_node.py`) on the reasoning that their pose-solve algorithms are
genuinely different (see below). That reasoning about the *algorithms* still
holds -- `solve_chassis_pose()` and `solve_ee_pose()` below are kept as
distinct functions, not merged into one. But splitting the *node/wiring*
layer over that distinction bought nothing except two files that each
declared nearly-identical parameters, subscribed nearly-identical topics, and
(in the two-node version) had one node importing the other's private
helpers across a module boundary. A human maintaining this later has one
place to read to understand "how does ground truth get published," one
parameter set, one set of subscriptions. Consolidated here on explicit
instruction from this project's user: different algorithms, same node.

Both solves share:
- **Frame handling (§4.4, critical)**: `cv2.solvePnP` returns a pose in the
  OpenCV optical frame (Z forward, X right, Y down). Neither solve rotates
  axes -- each raw solve is published as-is, `header.frame_id=
  'eval_camera_optical_frame'`. Two separate TF broadcasts then place each
  result in `world`: `world -> base_link_truth` (never `world -> base_link`,
  which would fight the robot's own `odom -> base_link` and corrupt the tf
  tree under test) and `world -> ee_truth` (a frame nobody else publishes,
  so no collision risk there). Composing either requires extrinsics this
  package does not yet produce from real calibration -- `world_t_camera`
  (shared, physically the same stationary-camera-in-world extrinsic for
  both), `cube_t_base_link`, `ee_tag_t_ee_frame` -- all exposed as ROS
  parameters defaulting to identity, clearly flagged as placeholders, NOT
  fabricated data.
- `marker_corners_from_detections()`, run **once per message** and shared by
  both solves below -- this package's `range_dictionary` marker population
  (cube faces, EE tag, floor tags) all decode from the same
  `Detection3DArray`, so there is no reason to re-parse it twice.

Where they differ:

**Chassis (§5 WP3)**: gathers ALL visible corners across ALL visible cube
faces and runs ONE `cv2.solvePnP` (`SOLVEPNP_ITERATIVE` + LM refine) over the
whole constellation -- NOT per-face solves averaged together, since
averaging in pose space discards information (corner-detection noise is
approximately isotropic/Gaussian in *pixel* space, not pose space).
Covariance: `cv2.solvePnP` doesn't return one, so this module forms one via
the standard Gauss-Newton approximation using `cv2.projectPoints`'s analytic
reprojection Jacobian at the solution:

    J = d(reprojection residual) / d([tx, ty, tz, rx, ry, rz])   (2N x 6)
    covariance ~= sigma_px^2 * pinv(J^T J)

`sigma_px` is estimated per-solve from the fit's own residual RMS (reduced-
chi-square style), floored at `SIGMA_PX_FLOOR` to avoid a spuriously zero
covariance on a near-exact synthetic fit -- a first-order local approximation
that assumes isotropic, independent per-corner noise, not exact. `pinv` (not
`inv`) because a single planar face makes the depth/rotation coupling in
J^T J singular or near-singular; the quality flag below, not the pinv, is
what actually gates trust in that case. A solve is marked `degraded` when
only one face, or only coplanar faces, are visible (`_is_coplanar()`'s
SVD-based check generalizes "one face" to "several faces that happen to be
coplanar, e.g. glued to the same panel") -- still solved and published, never
silently dropped, but with covariance inflated by
`DEGRADED_COVARIANCE_INFLATION` and a throttled warning logged.

**EE tag (§5 WP4)**: the physical EE target turned out to be a planar
`markers_x` x `markers_y` **ArUco grid array** (docs/ee_aruco_array.jpeg,
16 individual 4x4 markers, 70 mm each, 7 mm spacing) -- NOT a ChArUco board
as once suspected, and not the single marker the task doc originally
assumed either. See docs/eval_handoff.md for how that was resolved.
`solve_ee_pose()` gathers corners across however many of the array's
markers are visible this frame (0 to markers_x*markers_y -- occlusion/
framing make this partial, unlike the old binary single-marker
detected/not-detected) and runs one PnP over all of them, same
`_solve_pnp_with_jacobian_covariance()` helper as chassis. The solver flag
still follows the WP3 solver guidance's letter: exactly one marker visible
(4 points) is the single-planar-square case, `SOLVEPNP_IPPE_SQUARE`; two or
more visible markers is a general (still-planar) point set, for which
`SOLVEPNP_IPPE` -- IPPE's non-square-specific sibling -- is the appropriate
planar-PnP solver, not `SOLVEPNP_ITERATIVE`'s general (non-planar-aware)
iteration. No `QualityFlag`/`DEGRADED_COVARIANCE_INFLATION`: unlike chassis,
there is no non-coplanar case to be degraded relative to (the whole array is
one plane by construction), so there is nothing for that machinery to flag.
More markers visible naturally tightens the Jacobian-derived covariance on
its own -- a wider-baseline planar point set is better conditioned than a
single small marker, so "large depth, unreliable orientation" (§5 WP4's own
phrasing) is still what falls out when few/one marker is visible, and
improves smoothly as more of the array comes into frame, all without any
extra gating logic.

**Deliberate deviation from the doc's literal WP4 text, disclosed not
silently redesigned**: §5 WP4 says "design for the static case: arm sweeps
through many poses with base parked, hundreds of frames averaged per pose."
This project's user explicitly overrode that framing: the arm nominally
holds one position and *the entire point* of `/eval/ee_pose` is to surface
any real deviation/drift while it is supposedly holding still -- averaging
into one number per pose would hide exactly that signal. Accordingly there
is **no averaging, windowing, or temporal smoothing** for the EE branch:
every frame the EE tag is detected produces one independent, memoryless
publish; frames where it is not detected produce nothing (no stale-pose
fabrication). This is also the more literal reading of this package's own
§1 design rule ("ground truth must be a direct, memoryless measurement...
do not fuse observations with any motion-model-based filter") than the
doc's own WP4 text is.

Also flagged, not built (§5 WP4 "bonus, worth building", explicitly out of
scope by user decision): solving the arm-base -> chassis hand-eye extrinsic
(AX=XB, sweeping the arm while both the cube and the EE tag are visible). A
deliberate follow-up, not a silent drop.
"""

import dataclasses
import pathlib

import cv2
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
import numpy as np
from produce_picker_eval.aruco_detector import ee_grid_object_points
from produce_picker_eval.contracts import default_config_path, load_constellation, load_targets
from produce_picker_eval.ros_geometry import pose_from_matrix, rotation_matrix_to_quaternion
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from tf2_ros import TransformBroadcaster
from vision_msgs.msg import Detection3DArray

# Points whose constellation-frame spread has a third (out-of-plane) SVD
# singular value below this fraction of the largest are treated as
# coplanar -- see _is_coplanar().
COPLANAR_SINGULAR_RATIO = 1e-2

# Multiplicative covariance inflation applied to degraded (single-face or
# coplanar-only) CHASSIS solves only -- see solve_chassis_pose()'s docstring.
DEGRADED_COVARIANCE_INFLATION = 1.0e4

# Floor on the per-solve estimated pixel noise (px), shared by both solves.
SIGMA_PX_FLOOR = 0.1


@dataclasses.dataclass
class QualityFlag:
    """Result of the §5 WP3 ambiguity gate for one chassis pose solve."""

    degraded: bool
    reason: str  # 'no_markers' | 'solve_failed' | 'single_face' | 'coplanar_faces' | 'ok'
    num_faces_visible: int
    rms_reproj_px: float  # None if no solve was attempted


def _is_coplanar(points_3d, ratio_threshold=COPLANAR_SINGULAR_RATIO):
    """
    Return True if `points_3d` (N,3) lie, numerically, in a single plane.

    Uses the SVD of the centred point cloud: a genuinely 3D point set has a
    non-negligible third singular value relative to its largest (in-plane)
    one; a planar (or fewer-than-3-point) set does not.
    """
    points_3d = np.asarray(points_3d, dtype=float)
    if points_3d.shape[0] < 3:
        return True
    centered = points_3d - points_3d.mean(axis=0)
    singular_values = np.linalg.svd(centered, compute_uv=False)
    if singular_values[0] <= 0:
        return True
    return (singular_values[2] / singular_values[0]) < ratio_threshold


def _rt_to_matrix(rvec, tvec):
    """Build a 4x4 homogeneous transform from an OpenCV (rvec, tvec) pair."""
    T = np.eye(4)
    T[:3, :3], _ = cv2.Rodrigues(rvec)
    T[:3, 3] = tvec.ravel()
    return T


def _solve_pnp_with_jacobian_covariance(obj_pts, img_pts, K, dist, pnp_flags, sigma_px_floor):
    """
    Run solvePnP (+LM refine) and derive a Jacobian-based covariance.

    Shared by solve_chassis_pose() and solve_ee_pose() -- see module
    docstring for the full derivation (Gauss-Newton approximation via
    cv2.projectPoints' analytic reprojection Jacobian, sigma_px from the
    fit's own residual RMS, pinv for the near-singular single-planar case).
    `pnp_flags` is the caller's choice of solver (SOLVEPNP_ITERATIVE for the
    general constellation solve, SOLVEPNP_IPPE_SQUARE for the single-planar
    EE case -- see module docstring for why they differ).

    Returns (T, covariance, rms_reproj_px), or (None, None, None) if
    cv2.solvePnP itself fails to find a solution. Does NOT apply the
    chassis-specific quality-flag/degraded-inflation -- solve_chassis_pose()
    layers that on top itself, since it doesn't apply to the EE case.
    """
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, dist, flags=pnp_flags)
    if not ok:
        return None, None, None
    rvec, tvec = cv2.solvePnPRefineLM(obj_pts, img_pts, K, dist, rvec, tvec)

    proj, jac = cv2.projectPoints(obj_pts, rvec, tvec, K, dist)
    residuals = img_pts - proj.reshape(-1, 2)
    rms_reproj_px = float(np.sqrt(np.mean(np.sum(residuals ** 2, axis=1))))

    # cv2.projectPoints' jacobian columns are [rvec(3), tvec(3), f(2), c(2),
    # dist(...)]; reorder to ROS's [position, rotation] convention.
    pose_jac = np.hstack([jac[:, 3:6], jac[:, 0:3]])
    dof = max(1, pose_jac.shape[0] - 6)
    sigma_px = max(sigma_px_floor, float(np.sqrt(np.sum(residuals ** 2) / dof)))
    covariance = (sigma_px ** 2) * np.linalg.pinv(pose_jac.T @ pose_jac)

    return _rt_to_matrix(rvec, tvec), covariance, rms_reproj_px


def solve_chassis_pose(K, dist, constellation, marker_corners, sigma_px_floor=SIGMA_PX_FLOOR):
    """
    Solve one constellation PnP and derive a Jacobian-based covariance + quality flag.

    Plain, rclpy-free pose-solve logic, unit-testable without spinning a
    node. K/dist: camera intrinsics/distortion. constellation: result of
    `contracts.load_constellation()` (dict with a 'markers' key: dict[
    marker_id -> (4,3) array in cube_frame, metres]). marker_corners:
    dict[marker_id -> (4,2) array] of detected image-pixel corners (same
    corner order as constellation.yaml, §4.3: 0=TL,1=TR,2=BR,3=BL) --
    typically only the subset that was actually detected this frame.

    Returns (T_camera_cube, covariance, quality_flag):
    - T_camera_cube: 4x4 homogeneous transform, cube_frame -> camera OPTICAL
      frame (the raw, un-rotated solvePnP result -- see §4.4), or None if no
      solve was possible.
    - covariance: (6,6) array, ROS order [x, y, z, rot_x, rot_y, rot_z], or
      None if no solve was possible.
    - quality_flag: a QualityFlag; degraded=True and covariance already
      inflated whenever only one face, or only coplanar faces, were visible.
    """
    markers = constellation['markers']
    visible_ids = sorted(set(marker_corners) & set(markers))
    num_faces = len(visible_ids)

    if num_faces == 0:
        return None, None, QualityFlag(True, 'no_markers', 0, None)

    obj_pts = np.ascontiguousarray(
        np.concatenate([markers[mid] for mid in visible_ids], axis=0), dtype=np.float64)
    img_pts = np.ascontiguousarray(
        np.concatenate([marker_corners[mid] for mid in visible_ids], axis=0), dtype=np.float64)

    T, covariance, rms_reproj_px = _solve_pnp_with_jacobian_covariance(
        obj_pts, img_pts, K, dist, cv2.SOLVEPNP_ITERATIVE, sigma_px_floor)
    if T is None:
        return None, None, QualityFlag(True, 'solve_failed', num_faces, None)

    if num_faces == 1:
        reason = 'single_face'
    elif _is_coplanar(obj_pts):
        reason = 'coplanar_faces'
    else:
        reason = 'ok'
    degraded = reason != 'ok'
    if degraded:
        covariance = covariance * DEGRADED_COVARIANCE_INFLATION

    quality = QualityFlag(degraded, reason, num_faces, rms_reproj_px)
    return T, covariance, quality


def solve_ee_pose(
        K, dist, marker_corners, ee_marker_object_points, sigma_px_floor=SIGMA_PX_FLOOR):
    """
    Solve one planar PnP over whichever EE grid-array markers are visible this frame.

    Plain, rclpy-free pose-solve logic. K/dist: camera intrinsics/
    distortion. marker_corners: dict[marker_id -> (4,2) array] of detected
    image-pixel corners, typically only the subset actually detected this
    frame. ee_marker_object_points: dict[marker_id -> (4,3) array], the
    EE array's per-marker object points in the ee_frame (see
    aruco_detector.ee_grid_object_points() -- built once from targets.yaml's
    `ee_tag` block, not recomputed per call).

    Returns (T_camera_ee, covariance):
    - T_camera_ee: 4x4 homogeneous transform, ee_frame (the grid array's
      geometric centre) -> camera OPTICAL frame (the raw, un-rotated
      solvePnP result -- see §4.4), or None if none of the array's markers
      were visible this frame or the solve failed.
    - covariance: (6,6) array, ROS order [x, y, z, rot_x, rot_y, rot_z], or
      None under the same conditions as T_camera_ee.

    If no id in `ee_marker_object_points` is present in `marker_corners`
    (none of the array visible this frame), returns (None, None) immediately
    -- no stale-pose fabrication, per this module's no-averaging/no-fallback
    design (see module docstring). Otherwise gathers corners across every
    visible marker and solves once over all of them: `SOLVEPNP_IPPE_SQUARE`
    for the single-marker case (matches the old single-tag design exactly),
    `SOLVEPNP_IPPE` -- the general (non-square-specific) planar solver -- for
    two or more, since the array is planar by construction and IPPE_SQUARE
    itself only accepts exactly one square's 4 points.
    """
    visible_ids = sorted(set(marker_corners) & set(ee_marker_object_points))
    if not visible_ids:
        return None, None

    obj_pts = np.ascontiguousarray(
        np.concatenate([ee_marker_object_points[mid] for mid in visible_ids], axis=0),
        dtype=np.float64)
    img_pts = np.ascontiguousarray(
        np.concatenate([marker_corners[mid] for mid in visible_ids], axis=0), dtype=np.float64)

    pnp_flags = cv2.SOLVEPNP_IPPE_SQUARE if len(visible_ids) == 1 else cv2.SOLVEPNP_IPPE
    T, covariance, _ = _solve_pnp_with_jacobian_covariance(
        obj_pts, img_pts, K, dist, pnp_flags, sigma_px_floor)
    return T, covariance


def marker_corners_from_detections(msg, dictionary_name):
    """
    Extract dict[marker_id -> (4,2) px array] from a Detection3DArray.

    Inverse of aruco_detector's message-packing convention (its module
    docstring): only detections whose `id` is f'{dictionary_name}:<marker_id>'
    are decoded -- this is how the board dictionary's calibration-board
    detections, and any range-dictionary markers this node doesn't care
    about, are excluded without the caller needing to know about them.
    """
    prefix = f'{dictionary_name}:'
    corners = {}
    for det in msg.detections:
        if not det.id.startswith(prefix) or len(det.results) != 4:
            continue
        marker_id = int(det.id[len(prefix):])
        pts = np.zeros((4, 2), dtype=float)
        for hyp in det.results:
            idx = int(hyp.hypothesis.class_id)
            pts[idx, 0] = hyp.pose.pose.position.x
            pts[idx, 1] = hyp.pose.pose.position.y
        corners[marker_id] = pts
    return corners


def _pose_param_to_matrix(values):
    """Convert a [x,y,z,qx,qy,qz,qw] parameter list to a 4x4 transform."""
    x, y, z, qx, qy, qz, qw = values
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    T = np.eye(4)
    T[:3, :3] = np.array([
        [1 - 2 * (qy ** 2 + qz ** 2), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx ** 2 + qz ** 2), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx ** 2 + qy ** 2)],
    ])
    T[:3, 3] = [x, y, z]
    return T


def _build_pose_msg(header, T, covariance):
    """Build a PoseWithCovarianceStamped in the raw eval_camera_optical_frame (§4.4)."""
    msg = PoseWithCovarianceStamped()
    msg.header = header
    msg.header.frame_id = 'eval_camera_optical_frame'
    msg.pose.pose = pose_from_matrix(T[:3, :3], T[:3, 3])
    msg.pose.covariance = covariance.flatten().tolist()
    return msg


def _matrix_to_transform(T, header, child_frame_id, broadcaster):
    tf_msg = TransformStamped()
    tf_msg.header = header
    tf_msg.header.frame_id = 'world'
    tf_msg.child_frame_id = child_frame_id
    translation = T[:3, 3]
    qx, qy, qz, qw = rotation_matrix_to_quaternion(T[:3, :3])
    tf_msg.transform.translation.x = float(translation[0])
    tf_msg.transform.translation.y = float(translation[1])
    tf_msg.transform.translation.z = float(translation[2])
    tf_msg.transform.rotation.x = qx
    tf_msg.transform.rotation.y = qy
    tf_msg.transform.rotation.z = qz
    tf_msg.transform.rotation.w = qw
    broadcaster.sendTransform(tf_msg)


class GroundTruthPoseNode(Node):
    """
    rclpy wrapper: Detection3DArray -> chassis pose + EE pose, in one node.

    Subscribes `camera_info` (relative/remappable) and `/eval/detections`
    (fixed §4.4 name) once. Publishes `PoseWithCovarianceStamped` on both
    `/eval/chassis_pose` and `/eval/ee_pose` (fixed §4.4 names) and
    broadcasts both `world -> base_link_truth` and `world -> ee_truth`. See
    module docstring for why these two solves, which genuinely differ, still
    share one node.
    """

    def __init__(self):
        super().__init__('ground_truth_pose_node')
        self.declare_parameter('constellation_yaml', '')
        self.declare_parameter('targets_yaml', '')
        self.declare_parameter('world_t_camera', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        self.declare_parameter('cube_t_base_link', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        self.declare_parameter('ee_tag_t_ee_frame', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])

        constellation_override = self.get_parameter('constellation_yaml').value
        constellation_path = pathlib.Path(constellation_override) if constellation_override \
            else default_config_path('constellation.yaml')
        try:
            self._constellation = load_constellation(constellation_path)
        except FileNotFoundError:
            # Expected until WP2 (calibrate_constellation.py) has been run on
            # real hardware data -- NOT a reason to refuse to start. Chassis
            # solving is simply disabled (no /eval/chassis_pose, no
            # base_link_truth TF) until the file exists; the EE branch does
            # not depend on it and keeps working. A malformed *present* file
            # (ConstellationError) is a real config bug and still raises.
            self.get_logger().warn(
                f'ground_truth_pose_node: constellation_yaml not found at '
                f'{constellation_path} -- chassis pose solving disabled until '
                f'calibrate_constellation.py has been run; /eval/ee_pose is '
                f'unaffected.')
            self._constellation = None

        targets_override = self.get_parameter('targets_yaml').value
        targets_path = pathlib.Path(targets_override) if targets_override \
            else default_config_path('targets.yaml')
        cfg = load_targets(targets_path)
        # Only markers detected via the range dictionary pass belong to
        # either ground-truth solve (§4.1: cube/EE/floor tags all share
        # range_dictionary; the board dictionary is the calibration board
        # only and is never relevant here).
        self._range_dictionary = cfg['range_dictionary']
        self._ee_marker_object_points = ee_grid_object_points(cfg['ee_tag'])

        self._world_t_camera = _pose_param_to_matrix(self.get_parameter('world_t_camera').value)
        self._cube_t_base_link = _pose_param_to_matrix(
            self.get_parameter('cube_t_base_link').value)
        self._ee_tag_t_ee_frame = _pose_param_to_matrix(
            self.get_parameter('ee_tag_t_ee_frame').value)

        self._K = None
        self._dist = None

        self.chassis_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/eval/chassis_pose', 10)
        self.ee_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/eval/ee_pose', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(CameraInfo, 'camera_info', self._camera_info_cb, 10)
        self.create_subscription(
            Detection3DArray, '/eval/detections', self._detections_cb, 10)

    def _camera_info_cb(self, msg):
        self._K = np.array(msg.k, dtype=float).reshape(3, 3)
        self._dist = np.array(msg.d, dtype=float) if len(msg.d) > 0 else np.zeros(5)

    def _detections_cb(self, msg):
        if self._K is None:
            self.get_logger().warn(
                'ground_truth_pose_node: no camera_info received yet, dropping frame',
                throttle_duration_sec=5.0)
            return

        # Parsed once, fed to both solves below -- both read from the same
        # range-dictionary marker population (see module docstring).
        marker_corners = marker_corners_from_detections(msg, self._range_dictionary)

        self._solve_and_publish_chassis(msg.header, marker_corners)
        self._solve_and_publish_ee(msg.header, marker_corners)

    def _solve_and_publish_chassis(self, header, marker_corners):
        if self._constellation is None:
            return  # no constellation.yaml yet -- see __init__'s warning, logged once there

        T_camera_cube, covariance, quality = solve_chassis_pose(
            self._K, self._dist, self._constellation, marker_corners)

        if T_camera_cube is None:
            self.get_logger().warn(
                f'ground_truth_pose_node: no chassis pose solved ({quality.reason})',
                throttle_duration_sec=5.0)
            return

        if quality.degraded:
            self.get_logger().warn(
                f'ground_truth_pose_node: DEGRADED chassis solve ({quality.reason}, '
                f'{quality.num_faces_visible} face(s) visible) -- covariance inflated',
                throttle_duration_sec=5.0)

        self.chassis_pose_pub.publish(_build_pose_msg(header, T_camera_cube, covariance))

        T_world_base_link_truth = (
            self._world_t_camera @ T_camera_cube @ self._cube_t_base_link)
        _matrix_to_transform(
            T_world_base_link_truth, header, 'base_link_truth', self.tf_broadcaster)

    def _solve_and_publish_ee(self, header, marker_corners):
        T_camera_ee, covariance = solve_ee_pose(
            self._K, self._dist, marker_corners, self._ee_marker_object_points)

        if T_camera_ee is None:
            self.get_logger().debug(
                'ground_truth_pose_node: no EE array markers visible this frame, skipping',
                throttle_duration_sec=5.0)
            return

        self.ee_pose_pub.publish(_build_pose_msg(header, T_camera_ee, covariance))

        T_world_ee_truth = self._world_t_camera @ T_camera_ee @ self._ee_tag_t_ee_frame
        _matrix_to_transform(T_world_ee_truth, header, 'ee_truth', self.tf_broadcaster)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthPoseNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
