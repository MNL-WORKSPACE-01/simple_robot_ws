"""Hand-eye calibration result + camera<->base frame composition.

Ported from robot_pipeline/vision_to_base.py's transform half. The actual
hand-eye solve (handeye_solve.py on the dev PC) is offline tooling and stays
out of this package - only its output, config/handeye_solution.json, ships
here and is loaded by load_T_eef_camera().
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np


def load_T_eef_camera(path: Path) -> np.ndarray:
    """T_gripperframe_camera from the hand-eye solve's "final"/recommended
    method, as written by handeye_solve.py."""
    if not path.exists():
        raise FileNotFoundError(f"Hand-eye solution not found: {path}")
    with path.open("r", encoding="utf-8") as f:
        data = json.load(f)

    final = data.get("final")
    if final is None:
        raise KeyError(f"{path} has no 'final' entry - re-run handeye_solve.py.")
    return np.asarray(final["T_gripperframe_camera"]["T"], dtype=np.float64)


def compute_T_base_target(T_base_eef: np.ndarray, T_eef_camera: np.ndarray, T_camera_target: np.ndarray) -> np.ndarray:
    """T_base_target = T_base_eef @ T_eef_camera @ T_camera_target."""
    return T_base_eef @ T_eef_camera @ T_camera_target


def compute_tilt_deg(T_camera_target: np.ndarray) -> float:
    """Viewing/incidence angle: 0deg = marker plane faces the camera dead-on
    (best case for solvePnP), 90deg = viewed edge-on (least stable)."""
    n_hat = T_camera_target[:3, 2]
    n_hat = n_hat / np.linalg.norm(n_hat)
    line_of_sight = T_camera_target[:3, 3]
    line_of_sight = line_of_sight / np.linalg.norm(line_of_sight)
    cos_angle = float(np.clip(np.dot(-n_hat, line_of_sight), -1.0, 1.0))
    return math.degrees(math.acos(cos_angle))


def compute_signed_tilt_lr_deg(T_camera_target: np.ndarray) -> float:
    """Signed left/right tilt in the camera frame."""
    n_hat = T_camera_target[:3, 2]
    n_hat = n_hat / np.linalg.norm(n_hat)
    return math.degrees(math.atan2(n_hat[0], -n_hat[2]))


def compute_signed_tilt_ud_deg(T_camera_target: np.ndarray) -> float:
    """Signed up/down tilt in the camera frame."""
    n_hat = T_camera_target[:3, 2]
    n_hat = n_hat / np.linalg.norm(n_hat)
    return math.degrees(math.atan2(n_hat[1], -n_hat[2]))
