"""Camera I/O + intrinsics loading glue for the perception pipeline.

Ported from robot_pipeline/vision_to_base.py's camera/utility half. Marker
detection lives in aruco_detector.py, the camera<->base transform math lives
in handeye_transform.py, and FK lives in arm_kinematics.FKModel - this module
just ties a camera frame to those, kept deliberately thin (perception +
coordinate transform only, no IK/motion - see arm_perception_node.py for the
node that runs the loop and arm_kinematics.py for IK/motion).
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import cv2
import numpy as np


def load_intrinsics(path: Path) -> tuple[np.ndarray, np.ndarray]:
    if not path.exists():
        raise FileNotFoundError(f"Camera intrinsics not found: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    K = np.asarray(data["camera_matrix"], dtype=np.float64)
    dist = np.asarray(data["dist_coeffs"], dtype=np.float64).reshape(-1, 1)
    return K, dist


def open_camera(index: int | str, width: int, height: int, fps: int) -> cv2.VideoCapture:
    """index may be an integer device index or a device path (e.g.
    "/dev/videoArmCam", the udev symlink pinned to the arm camera's capture
    node by vendor:product - see 99-patrol-arm.rules). Prefer the path: this
    Pi exposes 30+ /dev/videoN nodes (its own camera ISP/codec stack plus the
    USB arm camera's capture *and* metadata-only nodes), so a bare integer
    index is not stable across reboots/replugs and can silently pick the
    metadata-only node, which hangs cv2.VideoCapture.
    """
    cap = cv2.VideoCapture(index, cv2.CAP_DSHOW) if os.name == "nt" else cv2.VideoCapture(index)
    if not cap.isOpened():
        raise RuntimeError(f"Could not open camera index={index}")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    return cap


def draw_text(img, text, pos, color, scale: float = 0.6, thickness: int = 2) -> None:
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv2.LINE_AA)
