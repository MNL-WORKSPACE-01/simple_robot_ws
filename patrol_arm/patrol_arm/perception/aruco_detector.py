"""ArUco marker detection for the perception pipeline.

Ported from robot_pipeline/vision_to_base.py's marker-pose half (the other
half - turning a marker pose into a base-frame target - is
perception/handeye_transform.py).

The "target board" is button_press_aruco_guided.py's setup: a primary marker
plus up to two auxiliary markers glued in a known offset around it, solved
together with a single solvePnP call for a more stable pose than any one
marker alone gives.
"""
from __future__ import annotations

import math

import cv2
import numpy as np


def _marker_object_points(marker_length_m: float) -> np.ndarray:
    half = marker_length_m / 2.0
    return np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float32,
    )


class ArucoTargetDetector:
    def __init__(
        self,
        dict_name: str = "DICT_4X4_50",
        target_marker_id: int = 1,
        target_marker_length_m: float = 0.02,
        aux_marker_id: int | None = 3,
        aux_offset_y_m: float = 0.06,
        right_marker_id: int | None = 6,
        right_offset_x_m: float = 0.064,
    ):
        self.target_marker_id = target_marker_id
        self.target_marker_length_m = target_marker_length_m
        self.target_board_marker_ids = tuple(
            mid for mid in (target_marker_id, aux_marker_id, right_marker_id) if mid is not None
        )

        marker_shape = _marker_object_points(target_marker_length_m)
        self._board_layout: dict[int, np.ndarray] = {target_marker_id: marker_shape.copy()}
        if aux_marker_id is not None:
            self._board_layout[aux_marker_id] = marker_shape + np.array([0.0, aux_offset_y_m, 0.0], dtype=np.float32)
        if right_marker_id is not None:
            self._board_layout[right_marker_id] = marker_shape + np.array([right_offset_x_m, 0.0, 0.0], dtype=np.float32)

        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        detector_params = cv2.aruco.DetectorParameters()
        detector_params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self._cv_detector = cv2.aruco.ArucoDetector(dictionary, detector_params)

    def detect_markers(self, gray: np.ndarray):
        """Returns (corners_list, ids) - ids is None if nothing was found."""
        corners_list, ids, _ = self._cv_detector.detectMarkers(gray)
        return corners_list, ids

    def estimate_single_marker_poses(self, corners_list, ids, K, dist, marker_length_m: float | None = None):
        """[(marker_id, T_camera_target, reproj_error_px), ...] for every
        detected marker, each solved independently at marker_length_m
        (defaults to target_marker_length_m)."""
        length = self.target_marker_length_m if marker_length_m is None else marker_length_m
        obj_points = _marker_object_points(length)
        results = []
        if ids is None:
            return results

        for corners, marker_id in zip(corners_list, ids.reshape(-1)):
            img_points = np.asarray(corners, dtype=np.float32).reshape(4, 2)
            ok, rvec, tvec = cv2.solvePnP(obj_points, img_points, K, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue

            projected, _ = cv2.projectPoints(obj_points, rvec, tvec, K, dist)
            diff = img_points - projected.reshape(-1, 2)
            reproj_error = float(math.sqrt(np.mean(np.sum(diff * diff, axis=1))))

            R, _ = cv2.Rodrigues(rvec)
            T_camera_target = np.eye(4, dtype=np.float64)
            T_camera_target[:3, :3] = R
            T_camera_target[:3, 3] = tvec.reshape(3)
            results.append((int(marker_id), T_camera_target, reproj_error))

        return results

    def estimate_target_board_pose(self, corners_list, ids, K, dist):
        """Solve the primary + auxiliary markers together for a single,
        more stable T_camera_target. Returns
        (T_camera_target, reproj_error_px, used_marker_ids) or None if no
        board marker is visible."""
        if ids is None:
            return None

        obj_points_all, img_points_all, used_marker_ids = [], [], []
        for corners, marker_id in zip(corners_list, ids.reshape(-1)):
            marker_id = int(marker_id)
            obj = self._board_layout.get(marker_id)
            if obj is None:
                continue
            obj_points_all.append(obj)
            img_points_all.append(np.asarray(corners, dtype=np.float32).reshape(4, 2))
            used_marker_ids.append(marker_id)

        if not obj_points_all:
            return None

        obj_points = np.concatenate(obj_points_all, axis=0).reshape(-1, 1, 3)
        img_points = np.concatenate(img_points_all, axis=0).reshape(-1, 1, 2)

        try:
            ok, rvec, tvec = cv2.solvePnP(obj_points, img_points, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
        except cv2.error:
            return None
        if not ok:
            return None

        projected, _ = cv2.projectPoints(obj_points, rvec, tvec, K, dist)
        diff = img_points.reshape(-1, 2) - projected.reshape(-1, 2)
        reproj_error = float(math.sqrt(np.mean(np.sum(diff * diff, axis=1))))

        R, _ = cv2.Rodrigues(rvec)
        T_camera_target = np.eye(4, dtype=np.float64)
        T_camera_target[:3, :3] = R
        T_camera_target[:3, 3] = tvec.reshape(3)

        return T_camera_target, reproj_error, sorted(set(used_marker_ids))


# ── Valve hole projection ──────────────────────────────────────────────
# The marker glued to the valve is only used for its plane (position +
# normal); the actual insertion point is the nearest dark circular hole
# inside Hailo's valve_handle bbox, projected onto that plane. Ported from
# button_press_aruco_guided.py's run_valve_hole_contact().

def detect_nearest_dark_hole_px(
    frame: np.ndarray,
    bbox,
    reference_px: tuple[float, float],
    hough_dp: float = 1.2,
    hough_param1: float = 80,
    hough_param2: float = 20,
    min_radius_ratio: float = 0.04,
    max_radius_ratio: float = 0.25,
) -> tuple[tuple[int, int] | None, bool]:
    """Find dark circular holes inside bbox (a hailo_detector.BBox) and
    return the one closest to reference_px (the marker's center pixel).
    Returns ((px, py), True) or (None, False)."""
    x0, y0 = max(0, bbox.x_min), max(0, bbox.y_min)
    x1, y1 = min(frame.shape[1], bbox.x_max), min(frame.shape[0], bbox.y_max)
    if x1 - x0 < 10 or y1 - y0 < 10:
        return None, False

    roi = frame[y0:y1, x0:x1]
    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (7, 7), 1.5)
    min_dim = min(roi.shape[0], roi.shape[1])

    circles = cv2.HoughCircles(
        blur, cv2.HOUGH_GRADIENT, dp=hough_dp, minDist=max(1, min_dim * 0.1),
        param1=hough_param1, param2=hough_param2,
        minRadius=max(1, int(min_dim * min_radius_ratio)),
        maxRadius=max(1, int(min_dim * max_radius_ratio)),
    )
    if circles is None or len(circles[0]) == 0:
        return None, False

    roi_mean_brightness = float(np.mean(gray))
    candidates = []
    for cx, cy, r in circles[0]:
        cx_i, cy_i, r_i = int(round(cx)), int(round(cy)), max(2, int(round(r * 0.5)))
        y_lo, y_hi = max(0, cy_i - r_i), min(gray.shape[0], cy_i + r_i)
        x_lo, x_hi = max(0, cx_i - r_i), min(gray.shape[1], cx_i + r_i)
        if y_hi <= y_lo or x_hi <= x_lo:
            continue
        center_brightness = float(np.mean(gray[y_lo:y_hi, x_lo:x_hi]))
        if center_brightness >= roi_mean_brightness:
            continue  # not darker than the surrounding area -> probably noise, not a hole
        candidates.append((x0 + cx, y0 + cy))

    if not candidates:
        return None, False

    ref_x, ref_y = reference_px
    nearest = min(candidates, key=lambda pt: (pt[0] - ref_x) ** 2 + (pt[1] - ref_y) ** 2)
    return (int(round(nearest[0])), int(round(nearest[1]))), True


def project_pixel_to_plane_camera_xyz(pixel_xy, K, dist, plane_point, plane_normal) -> np.ndarray | None:
    """Intersect the camera ray through pixel_xy with a plane (plane_point,
    plane_normal, both in camera frame). None if the ray is ~parallel to the
    plane or the plane is behind the camera."""
    pt = np.array([[[float(pixel_xy[0]), float(pixel_xy[1])]]], dtype=np.float32)
    undistorted = cv2.undistortPoints(pt, K, dist)
    ray = np.array([undistorted[0, 0, 0], undistorted[0, 0, 1], 1.0], dtype=np.float64)
    ray = ray / np.linalg.norm(ray)

    denom = float(np.dot(plane_normal, ray))
    if abs(denom) <= 1e-9:
        return None
    t = float(np.dot(plane_normal, plane_point) / denom)
    if t <= 0.0:
        return None
    return ray * t


def compute_hole_target_base_xyz(
    hole_px: tuple[int, int],
    T_camera_marker: np.ndarray,
    T_base_eef: np.ndarray,
    T_eef_camera: np.ndarray,
    K,
    dist,
) -> tuple[np.ndarray | None, np.ndarray | None]:
    """Project hole_px onto the marker's plane and convert to base frame.
    Returns (pos_base_m, plane_normal_camera) or (None, None) on failure."""
    plane_point = T_camera_marker[:3, 3]
    plane_normal = T_camera_marker[:3, 2]
    plane_normal = plane_normal / np.linalg.norm(plane_normal)

    hit = project_pixel_to_plane_camera_xyz(hole_px, K, dist, plane_point, plane_normal)
    if hit is None:
        return None, None

    T_camera_hole = np.eye(4, dtype=np.float64)
    T_camera_hole[:3, 3] = hit
    T_base_target = T_base_eef @ T_eef_camera @ T_camera_hole
    return T_base_target[:3, 3], plane_normal
