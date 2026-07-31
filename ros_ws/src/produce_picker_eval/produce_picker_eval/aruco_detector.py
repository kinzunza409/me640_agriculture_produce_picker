"""
WP3 (§5): ArUco detector node -- image_raw + camera_info -> Detection3DArray.

Subscribes `image_raw` (sensor_msgs/Image) and `camera_info`
(sensor_msgs/CameraInfo); knows nothing about V4L2 -- this decoupling is
deliberate (§5 WP3) so the same node can replay from rosbags or point at the
D435i colour stream by remap. Runs two detection passes per image, one per
dictionary from targets.yaml (`range_dictionary`, `board_dictionary`) --
cheap, and it structurally prevents ID cross-contamination between the two
marker populations (§4.1).

Message-packing convention (fills a gap in §4 -- vision_msgs/Detection3DArray
has no native field for raw 2D pixel corners, and ground_truth_pose_node needs
exactly those, in a consistent distortion model, to run its own aggregate
PnP solve: "gathers ALL visible corners across ALL visible faces and runs
ONE cv2.solvePnP", §5 WP3). Publishing a per-marker *pose* here instead
would silently degrade to a per-face-solve-then-combine design, which the
doc explicitly rules out. So each `Detection3D` packs one physical marker
as:

- `id`: f'{dictionary_name}:{marker_id}' -- disambiguates the two
  dictionary passes; only `range_dictionary` IDs are meaningful to
  ground_truth_pose_node/constellation.yaml.
- `results`: exactly 4 `ObjectHypothesisWithPose`, one per detected corner,
  in OpenCV ArUco order (0=TL, 1=TR, 2=BR, 3=BL -- matches constellation.yaml
  §4.3). `hypothesis.class_id` is the corner index ('0'..'3');
  `pose.pose.position.x/y` is the raw (distorted) pixel coordinate, z=0;
  `hypothesis.score` carries the *marker's* informational single-marker
  reprojection error in px (same value on all 4 -- debug only,
  ground_truth_pose_node does not use it).
- `bbox`: an informational single-marker solvePnP pose (only computed when
  the marker's physical size is known from targets.yaml) plus physical
  marker size (size.x=size.y=marker_length_m, size.z=0). Debug/
  visualization only -- ground_truth_pose_node ignores it and re-solves the
  whole constellation from `results` instead.

Corners are published in the camera's raw (distorted) pixel frame, matching
what `cv2.solvePnP(..., K, dist)` expects downstream; `detectMarkers` does
not correct lens distortion and none is applied here -- undistorting first
would force every downstream consumer to special-case dist=0.
"""

import dataclasses
import pathlib

import cv2
from geometry_msgs.msg import Pose
import numpy as np
from produce_picker_eval.contracts import default_config_path, load_targets
from produce_picker_eval.ros_geometry import pose_from_rt
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import (
    BoundingBox3D,
    Detection3D,
    Detection3DArray,
    ObjectHypothesis,
    ObjectHypothesisWithPose,
)

CORNER_NAMES = ('0', '1', '2', '3')  # OpenCV ArUco order: TL, TR, BR, BL


def _dictionary(name):
    return cv2.aruco.Dictionary_get(getattr(cv2.aruco, name))


def detector_parameters():
    """
    Build ArUco detector parameters with CORNER_REFINE_SUBPIX enabled.

    Sub-pixel corner refinement is required by §5 WP3 -- it is the
    difference between corner localization noise of ~0.5-1 px
    (contour-only) and ~0.1-0.3 px, and ground_truth_pose_node's Jacobian-derived
    covariance directly inherits whatever noise floor the detector hands it.
    """
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return params


def detect_markers(image, K, dist, dictionary_name, parameters=None):
    """
    Detect all ArUco markers of one dictionary in `image`.

    Plain, rclpy-free detection logic (§5 WP3: "Factor the actual per-image
    detection logic into a plain function ... separate from the rclpy
    plumbing, so it's unit-testable without spinning a node").

    K/dist are accepted for interface symmetry with the rest of the
    pipeline but are NOT used here: this OpenCV build's
    `cv2.aruco.detectMarkers` works directly on raw (distorted) pixel data
    and does not take a camera model, and `testing/synth.py`'s ground-truth
    corners are likewise given in the raw distorted image -- so the corners
    returned here stay in that same space and are consumed downstream by
    `cv2.solvePnP(..., K, dist)`, which models the distortion itself.
    Undistorting the image first would force every downstream consumer to
    special-case dist=0.

    image: (H,W) or (H,W,3) numpy array (converted to grayscale internally
    if needed). dictionary_name: e.g. 'DICT_4X4_250' (targets.yaml
    `range_dictionary` or `board_dictionary`).

    Returns dict[marker_id -> (4,2) float64 array] of image-pixel corners,
    OpenCV ArUco order (0=top-left, 1=top-right, 2=bottom-right,
    3=bottom-left), one entry per detected marker.
    """
    if image.ndim == 3:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    else:
        gray = image
    dictionary = _dictionary(dictionary_name)
    params = parameters if parameters is not None else detector_parameters()
    corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=params)
    result = {}
    if ids is not None:
        for corner_set, marker_id in zip(corners, ids.flatten()):
            result[int(marker_id)] = np.asarray(corner_set, dtype=float).reshape(4, 2)
    return result


def marker_object_points(marker_length_m):
    """
    Build the (4,3) planar object-point square for a single-marker PnP solve.

    Centred at the marker origin, z=0, matching the corner order used
    everywhere else in this package (0=TL, 1=TR, 2=BR, 3=BL) and the sign
    convention in constellation.yaml (§4.3 sample).
    """
    half = marker_length_m / 2.0
    return np.array([
        [-half, half, 0.0],
        [half, half, 0.0],
        [half, -half, 0.0],
        [-half, -half, 0.0],
    ])


def ee_grid_marker_ids(ee_cfg):
    """Return the sorted list of marker ids used by the EE grid array (§ee_tag)."""
    n = ee_cfg['markers_x'] * ee_cfg['markers_y']
    first = ee_cfg['first_marker_id']
    return list(range(first, first + n))


def ee_grid_object_points(ee_cfg):
    """
    Build dict[marker_id -> (4,3) object points] for the EE ArUco grid array.

    The EE target (docs/ee_aruco_array.jpeg) is a planar `markers_x` x
    `markers_y` grid of individual range_dictionary markers -- NOT a ChArUco
    board (see docs/eval_handoff.md) -- laid out row-major (row 0 = top,
    column 0 = left, left to right then top to bottom) starting at
    `first_marker_id`. Same (normal=+Z, X=right, Y=up) convention and corner
    winding as marker_object_points() (0=TL, 1=TR, 2=BR, 3=BL), all centred
    on the whole array's geometric centre (not per-marker) -- that centre is
    what `ee_frame`/`ee_truth` refers to.
    """
    markers_x = ee_cfg['markers_x']
    markers_y = ee_cfg['markers_y']
    length = ee_cfg['marker_length_m']
    sep = ee_cfg['marker_separation_m']
    half = length / 2.0
    pitch = length + sep
    width = markers_x * length + (markers_x - 1) * sep
    height = markers_y * length + (markers_y - 1) * sep

    ids = ee_grid_marker_ids(ee_cfg)
    points = {}
    for row in range(markers_y):
        cy = height / 2.0 - half - row * pitch
        for col in range(markers_x):
            cx = -width / 2.0 + half + col * pitch
            marker_id = ids[row * markers_x + col]
            points[marker_id] = np.array([
                [cx - half, cy + half, 0.0],
                [cx + half, cy + half, 0.0],
                [cx + half, cy - half, 0.0],
                [cx - half, cy - half, 0.0],
            ])
    return points


def build_marker_length_map(cfg):
    """Build dict[marker_id -> physical marker_length_m] from targets.yaml (§4.1)."""
    lengths = {}
    cube = cfg['cube']
    for marker_id in cube['faces'].values():
        lengths[marker_id] = cube['marker_length_m']
    ee = cfg['ee_tag']
    for marker_id in ee_grid_marker_ids(ee):
        lengths[marker_id] = ee['marker_length_m']
    return lengths


@dataclasses.dataclass
class MarkerDebugInfo:
    """Per-marker informational data for /eval/debug_image drawing only."""

    dictionary_name: str
    marker_id: int
    corners: np.ndarray  # (4,2) px
    marker_length_m: float  # None if unknown
    rvec: np.ndarray  # None if no single-marker solve was possible
    tvec: np.ndarray
    reproj_error_px: float  # None if no single-marker solve was possible


def image_msg_to_gray(msg):
    """Convert a sensor_msgs/Image (mono8/bgr8/rgb8) to a 2D uint8 numpy array."""
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding == 'mono8':
        return arr.reshape(msg.height, msg.width).copy()
    if msg.encoding == 'bgr8':
        bgr = arr.reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    if msg.encoding == 'rgb8':
        rgb = arr.reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    raise ValueError(f'unsupported image encoding: {msg.encoding!r}')


def bgr_to_image_msg(bgr, header):
    """Wrap a (H,W,3) uint8 BGR numpy array into a sensor_msgs/Image."""
    msg = Image()
    msg.header = header
    msg.height, msg.width = bgr.shape[:2]
    msg.encoding = 'bgr8'
    msg.is_bigendian = 0
    msg.step = bgr.shape[1] * 3
    msg.data = np.ascontiguousarray(bgr, dtype=np.uint8).tobytes()
    return msg


def draw_debug_image(gray, debug_infos, K, dist):
    """Draw marker outlines/IDs/axes/reprojection error onto a BGR debug frame."""
    img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    for info in debug_infos:
        pts = info.corners.astype(int)
        cv2.polylines(img, [pts.reshape(-1, 1, 2)], True, (0, 200, 0), 2, cv2.LINE_AA)
        label = f'{info.dictionary_name}:{info.marker_id}'
        cv2.putText(
            img, label, (int(pts[0, 0]), int(pts[0, 1]) - 6),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
        if info.rvec is not None:
            cv2.drawFrameAxes(
                img, K, dist, info.rvec, info.tvec, info.marker_length_m * 0.5)
        if info.reproj_error_px is not None:
            cv2.putText(
                img, f'{info.reproj_error_px:.2f}px',
                (int(pts[0, 0]), int(pts[0, 1]) + 14),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
    return img


class ArucoDetectorNode(Node):
    """
    rclpy wrapper around detect_markers(): image_raw+camera_info -> Detection3DArray.

    `image_raw`/`camera_info` are subscribed under relative (remappable)
    names -- see the module docstring's decoupling rationale. `/eval/
    detections` and `/eval/debug_image` are published under their fixed
    §4.4 names. The debug image is only rendered/published while something
    is subscribed to it (checked via get_subscription_count()), since the
    per-detection drawing work is not free.
    """

    def __init__(self):
        super().__init__('aruco_detector')
        self.declare_parameter('targets_yaml', '')
        targets_override = self.get_parameter('targets_yaml').value
        targets_path = pathlib.Path(targets_override) if targets_override \
            else default_config_path('targets.yaml')
        self._cfg = load_targets(targets_path)
        self._range_dict = self._cfg['range_dictionary']
        self._board_dict = self._cfg['board_dictionary']
        self._marker_lengths = build_marker_length_map(self._cfg)
        self._detector_params = detector_parameters()

        self._K = None
        self._dist = None

        self.detections_pub = self.create_publisher(Detection3DArray, '/eval/detections', 10)
        self.debug_pub = self.create_publisher(Image, '/eval/debug_image', 1)

        self.create_subscription(CameraInfo, 'camera_info', self._camera_info_cb, 10)
        self.create_subscription(Image, 'image_raw', self._image_cb, 10)

    def _camera_info_cb(self, msg):
        self._K = np.array(msg.k, dtype=float).reshape(3, 3)
        self._dist = np.array(msg.d, dtype=float) if len(msg.d) > 0 else np.zeros(5)

    def _image_cb(self, msg):
        if self._K is None:
            self.get_logger().warn(
                'aruco_detector: no camera_info received yet, dropping frame',
                throttle_duration_sec=5.0)
            return

        gray = image_msg_to_gray(msg)
        detections = []
        debug_infos = []
        want_debug = self.debug_pub.get_subscription_count() > 0

        for dict_name in (self._range_dict, self._board_dict):
            found = detect_markers(gray, self._K, self._dist, dict_name, self._detector_params)
            for marker_id, corners in found.items():
                length = self._marker_lengths.get(marker_id)
                det, dbg = self._build_detection(msg.header, dict_name, marker_id, corners, length)
                detections.append(det)
                if want_debug:
                    debug_infos.append(dbg)

        out = Detection3DArray()
        out.header = msg.header
        out.detections = detections
        self.detections_pub.publish(out)

        if want_debug:
            debug_img = draw_debug_image(gray, debug_infos, self._K, self._dist)
            self.debug_pub.publish(bgr_to_image_msg(debug_img, msg.header))

    def _build_detection(self, header, dict_name, marker_id, corners, marker_length_m):
        det = Detection3D()
        det.header = header
        det.id = f'{dict_name}:{marker_id}'

        rvec = tvec = None
        reproj_error_px = None
        if marker_length_m is not None:
            obj = marker_object_points(marker_length_m)
            ok, rvec, tvec = cv2.solvePnP(
                obj, corners, self._K, self._dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                proj, _ = cv2.projectPoints(obj, rvec, tvec, self._K, self._dist)
                reproj_error_px = float(np.sqrt(
                    np.mean(np.sum((proj.reshape(-1, 2) - corners) ** 2, axis=1))))
                bbox = BoundingBox3D()
                bbox.center = pose_from_rt(rvec, tvec)
                bbox.size.x = marker_length_m
                bbox.size.y = marker_length_m
                bbox.size.z = 0.0
                det.bbox = bbox
            else:
                rvec = tvec = None

        results = []
        for idx, corner_name in enumerate(CORNER_NAMES):
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis = ObjectHypothesis(class_id=corner_name, score=reproj_error_px or 0.0)
            corner_pose = Pose()
            corner_pose.position.x = float(corners[idx, 0])
            corner_pose.position.y = float(corners[idx, 1])
            corner_pose.position.z = 0.0
            corner_pose.orientation.w = 1.0
            hyp.pose.pose = corner_pose
            results.append(hyp)
        det.results = results

        debug_info = MarkerDebugInfo(
            dictionary_name=dict_name, marker_id=marker_id, corners=corners,
            marker_length_m=marker_length_m, rvec=rvec, tvec=tvec,
            reproj_error_px=reproj_error_px)
        return det, debug_info


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetectorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
