"""
Shared synthetic scene renderer (§6.1).

Every Phase-2 work package (WP1/WP2/WP3/WP5) tests against this module, so
it must be solid before any of them starts — this is why it is built in
single-threaded Phase 1, not parallelised.

Given camera intrinsics (K, dist), a `Target` (a rigid set of planar ArUco
`Face`s defined in a local target frame), and a pose from that target frame
to the camera, `render()` produces a realistic grayscale image *and* the
exact projected corner positions used to build it — ground truth by
construction, no detector round-trip involved in producing it.

Pipeline (§6.1):
1. compute 3D corners in the target frame (Face.corners_local, already
   given by the caller) and project them through the known pose;
2. per planar face, generate the ideal marker bitmap and warp it onto the
   image via the homography induced by the projected corners
   (cv2.warpPerspective);
3. composite faces with back-face culling (face normal . view direction)
   and depth ordering (painter's algorithm, far-to-near);
4. optionally add Gaussian pixel noise, blur, and vignetting.
"""

import dataclasses

import cv2
import numpy as np


@dataclasses.dataclass
class Face:
    """
    One planar marker face of a synthetic target.

    corners_local: (4,3) array in the target-local frame, OpenCV ArUco
    corner convention (0=top-left, 1=top-right, 2=bottom-right,
    3=bottom-left of the marker as printed/drawn).
    """

    marker_id: int
    corners_local: np.ndarray  # (4, 3)
    dictionary: str

    def __post_init__(self):
        self.corners_local = np.asarray(self.corners_local, dtype=float).reshape(4, 3)

    def normal_local(self):
        # Corners wind clockwise as seen from the outward-normal side (§4.3
        # convention: 0=TL,1=TR,2=BR,3=BL, matching a camera photographing
        # the face head-on). For that winding, cross(TR-TL, BL-TL) points
        # INTO the face; cross(BL-TL, TR-TL) is the outward normal.
        v1 = self.corners_local[1] - self.corners_local[0]  # TL->TR
        v2 = self.corners_local[3] - self.corners_local[0]  # TL->BL
        n = np.cross(v2, v1)
        return n / np.linalg.norm(n)

    def centroid_local(self):
        return self.corners_local.mean(axis=0)


@dataclasses.dataclass
class Target:
    faces: list  # list[Face]

    def face_by_id(self, marker_id):
        for f in self.faces:
            if f.marker_id == marker_id:
                return f
        raise KeyError(marker_id)


def _dictionary(name):
    return cv2.aruco.Dictionary_get(getattr(cv2.aruco, name))


_MARKER_IMG_CACHE = {}


def _marker_image(dictionary_name, marker_id, px=256):
    key = (dictionary_name, marker_id, px)
    if key not in _MARKER_IMG_CACHE:
        d = _dictionary(dictionary_name)
        _MARKER_IMG_CACHE[key] = cv2.aruco.drawMarker(d, marker_id, px)
    return _MARKER_IMG_CACHE[key]


def project_points(K, dist, rvec, tvec, points_local):
    pts, _ = cv2.projectPoints(
        np.asarray(points_local, dtype=float).reshape(-1, 1, 3), rvec, tvec, K, dist)
    return pts.reshape(-1, 2)


def render(K, dist, image_size, target, T_cam_target,
           corner_noise_sigma_px=0.0, pixel_noise_sigma=0.0,
           blur_ksize=0, vignette_strength=0.0, background=200, rng=None):
    """
    Render a synthetic view of `target` through a camera at pose T_cam_target.

    K/dist are the camera intrinsics. T_cam_target is 4x4, target frame ->
    camera OPTICAL frame (Z forward, X right, Y down; see §4.4).

    corner_noise_sigma_px: Gaussian jitter (px) applied to each projected
    corner before warping -- models sub-pixel corner-detector localization
    noise. Use this for pose-solve noise-sweep tests (§6.2 test 2).
    pixel_noise_sigma / blur_ksize / vignette_strength: image-level
    realism knobs (§6.1 item 4) -- sensor noise, defocus, lens shading.

    Returns (image (H,W) uint8, ground_truth) where ground_truth is
    dict[marker_id -> {'corners_img': (4,2) or None, 'visible': bool,
    'facing': float, 'mean_depth': float}]. `corners_img` is the EXACT
    (noise-free unless corner_noise_sigma_px>0) projection -- the ground
    truth this whole module exists to provide.
    """
    rng = rng or np.random.default_rng()
    width, height = image_size
    img = np.full((height, width), background, dtype=np.uint8)

    R = T_cam_target[:3, :3]
    t = T_cam_target[:3, 3]
    rvec, _ = cv2.Rodrigues(R)
    tvec = t.reshape(3, 1)
    cam_pos_local = -R.T @ t  # camera origin, expressed in target-local frame

    ground_truth = {}
    depth_ordered = []

    for face in target.faces:
        normal_local = face.normal_local()
        view_vec = cam_pos_local - face.centroid_local()
        view_vec = view_vec / np.linalg.norm(view_vec)
        facing = float(np.dot(normal_local, view_vec))

        corners_cam = (R @ face.corners_local.T).T + t
        mean_depth = float(corners_cam[:, 2].mean())

        if facing <= 0 or mean_depth <= 0:
            ground_truth[face.marker_id] = {
                'corners_img': None, 'visible': False,
                'facing': facing, 'mean_depth': mean_depth}
            continue

        corners_img = project_points(K, dist, rvec, tvec, face.corners_local)
        ground_truth[face.marker_id] = {
            'corners_img': corners_img.copy(), 'visible': True,
            'facing': facing, 'mean_depth': mean_depth}
        depth_ordered.append((mean_depth, face, corners_img))

    depth_ordered.sort(key=lambda item: -item[0])  # far to near (painter's algorithm)

    for _, face, corners_img in depth_ordered:
        dst = corners_img.astype(np.float32)
        if corner_noise_sigma_px > 0:
            dst = dst + rng.normal(0, corner_noise_sigma_px, dst.shape).astype(np.float32)

        marker_img = _marker_image(face.dictionary, face.marker_id)
        h, w = marker_img.shape
        src = np.array([[0, 0], [w, 0], [w, h], [0, h]], dtype=np.float32)
        Hmat = cv2.getPerspectiveTransform(src, dst)

        warped = cv2.warpPerspective(
            marker_img, Hmat, (width, height),
            flags=cv2.INTER_LINEAR, borderValue=0)
        mask = cv2.warpPerspective(
            np.full((h, w), 255, dtype=np.uint8), Hmat, (width, height),
            flags=cv2.INTER_NEAREST, borderValue=0)
        img = np.where(mask > 0, warped, img)

    if vignette_strength > 0:
        img = _apply_vignette(img, vignette_strength)

    if blur_ksize and blur_ksize > 0:
        k = int(blur_ksize) | 1  # force odd
        img = cv2.GaussianBlur(img, (k, k), 0)

    if pixel_noise_sigma > 0:
        noise = rng.normal(0, pixel_noise_sigma, img.shape)
        img = np.clip(img.astype(np.float32) + noise, 0, 255).astype(np.uint8)

    return img, ground_truth


def _apply_vignette(img, strength):
    h, w = img.shape
    yy, xx = np.mgrid[0:h, 0:w]
    cx, cy = w / 2.0, h / 2.0
    r = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2)
    r_norm = r / r.max()
    falloff = 1.0 - strength * (r_norm ** 2)
    return np.clip(img.astype(np.float32) * falloff, 0, 255).astype(np.uint8)


# ---------------------------------------------------------------------------
# Target builders
# ---------------------------------------------------------------------------

# Per-face (outward normal, in-plane U [right], V [up]) basis, with corners
# built as TL=center-Uh+Vh, TR=center+Uh+Vh, BR=center+Uh-Vh, BL=center-Uh-Vh
# below. That winding makes Face.normal_local() (which computes
# cross(TL->BL, TL->TR) -- see its docstring) equal U x V, so U x V ==
# normal is what's required here for correct back-face-culling sign.
# Verified by assertion in nominal_cube_target(). Only front/left/top are
# populated -- REDUCED SCOPE (user decision): the physical cube only carries
# markers on 3 of its 5 faces, no right/back.
_CUBE_FACE_BASIS = {
    'front': (np.array([0., 0., 1.]), np.array([1., 0., 0.]), np.array([0., 1., 0.])),
    'left':  (np.array([-1., 0., 0.]), np.array([0., 0., 1.]), np.array([0., 1., 0.])),
    'top':   (np.array([0., 1., 0.]), np.array([1., 0., 0.]), np.array([0., 0., -1.])),
}


def nominal_cube_target(cfg, face_pose_perturbations=None):
    """
    Build the idealized (perfect-cube) synthetic target.

    Reads config/targets.yaml's `cube` block: edge_m for face-plane offset,
    marker_length_m for the marker-corner half-extent (matches the
    constellation.yaml §4.3 sample exactly for the front face).

    This idealized geometry is only for synthetic testing -- the real cube
    is "rigid, not precise" and its actual geometry is solved by WP2's
    bundle adjustment, never assumed.

    face_pose_perturbations: optional dict[face_name -> 4x4 SE(3)] applied
    to that face's corners (about the face centroid) before returning --
    use this to build the perturbed-known-poses input for the BA-recovery
    test (§6.2 test 5).
    """
    cube = cfg['cube']
    edge = cube['edge_m']
    marker_h = cube['marker_length_m'] / 2.0
    dictionary = cfg['range_dictionary']
    half_edge = edge / 2.0

    faces = []
    for name, marker_id in cube['faces'].items():
        normal, u, v = _CUBE_FACE_BASIS[name]
        cross_check = np.cross(u, v)
        assert np.allclose(cross_check, normal, atol=1e-9), (
            f'face {name}: U x V != normal ({cross_check} != {normal})')
        center = normal * half_edge
        corners = np.array([
            center - u * marker_h + v * marker_h,  # top-left
            center + u * marker_h + v * marker_h,  # top-right
            center + u * marker_h - v * marker_h,  # bottom-right
            center - u * marker_h - v * marker_h,  # bottom-left
        ])
        if face_pose_perturbations and name in face_pose_perturbations:
            T = face_pose_perturbations[name]
            centroid = corners.mean(axis=0)
            local = corners - centroid
            corners = (T[:3, :3] @ local.T).T + centroid + T[:3, 3]
        faces.append(Face(marker_id, corners, dictionary))

    return Target(faces=faces)


def ee_grid_target(ee_cfg, dictionary):
    """
    Build the EE ArUco grid array target (docs/ee_aruco_array.jpeg) for WP4 synthetic tests.

    `ee_cfg` is targets.yaml's `ee_tag` block: `markers_x` x `markers_y`
    individual markers on one plane, row-major (row 0 = top, column 0 =
    left, left-to-right then top-to-bottom), ids `first_marker_id`.. --
    **not** a ChArUco board (see docs/eval_handoff.md item 1, resolved), and
    not the single marker an earlier design iteration also assumed (that
    design's now-removed `single_marker_target()` used the same
    (normal=+Z, u=+X, v=+Y) basis this function reuses below).

    Deliberately recomputes the same grid geometry as
    aruco_detector.ee_grid_object_points() independently rather than
    importing it: that module has a hard rclpy import (only actually needed
    by its ArucoDetectorNode class), which this host-testable module must
    stay free of. The two conventions MUST match
    exactly -- ground_truth_pose_node.solve_ee_pose() uses
    ee_grid_object_points() as its PnP object points, while this function's
    ground truth is what render() projects -- see
    test_synth.py::test_ee_grid_target_matches_ee_grid_object_points for the
    cross-check (there, not here, since only that test's own module is free
    to import aruco_detector).
    """
    markers_x = ee_cfg['markers_x']
    markers_y = ee_cfg['markers_y']
    length = ee_cfg['marker_length_m']
    sep = ee_cfg['marker_separation_m']
    first_id = ee_cfg['first_marker_id']
    half = length / 2.0
    pitch = length + sep
    width = markers_x * length + (markers_x - 1) * sep
    height = markers_y * length + (markers_y - 1) * sep

    _, u, v = _CUBE_FACE_BASIS['front']  # normal=+Z, u=+X (right), v=+Y (up)
    faces = []
    for row in range(markers_y):
        cy = height / 2.0 - half - row * pitch
        for col in range(markers_x):
            cx = -width / 2.0 + half + col * pitch
            marker_id = first_id + row * markers_x + col
            center = cx * u + cy * v
            corners = np.array([
                center - u * half + v * half,  # top-left
                center + u * half + v * half,  # top-right
                center + u * half - v * half,  # bottom-right
                center - u * half - v * half,  # bottom-left
            ])
            faces.append(Face(marker_id, corners, dictionary))
    return Target(faces=faces)


def look_at_pose(cam_pos, target_pos=(0.0, 0.0, 0.0), up=(0.0, -1.0, 0.0)):
    """
    Build a 4x4 T_cam_target for a camera looking at a target point.

    OpenCV optical-frame convention (Z forward, X right, Y down); camera at
    `cam_pos` (target-local frame) looking at `target_pos`. Convenience for
    test scene setup.
    """
    cam_pos = np.asarray(cam_pos, dtype=float)
    target_pos = np.asarray(target_pos, dtype=float)
    up = np.asarray(up, dtype=float)

    z = target_pos - cam_pos
    z = z / np.linalg.norm(z)
    x = np.cross(up, z)
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)

    R_target_to_cam_axes = np.stack([x, y, z], axis=0)  # rows = camera axes in target frame
    t = -R_target_to_cam_axes @ cam_pos

    T = np.eye(4)
    T[:3, :3] = R_target_to_cam_axes
    T[:3, 3] = t
    return T
