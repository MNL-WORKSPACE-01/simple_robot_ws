"""Static robot configuration: home pose, servo/joint naming, hardware limits.

Paths (URDF, config/*.yaml) resolve through the installed package share
directory so this works the same whether running from `ros2 run` or directly
from the source tree during development.
"""
from __future__ import annotations

from pathlib import Path

import yaml

try:
    from ament_index_python.packages import get_package_share_directory
    _SHARE_DIR = Path(get_package_share_directory("patrol_arm"))
except Exception:
    # Not installed yet - fall back to the source tree (e.g. running tests
    # directly, or `python3 -m patrol_arm.tasks.button_task`).
    _SHARE_DIR = Path(__file__).resolve().parent.parent

CONFIG_DIR = _SHARE_DIR / "config"
URDF_PATH = _SHARE_DIR / "urdf" / "so101.urdf"

# Servo id (== URDF/PyBullet joint name) <-> semantic joint name. The servo ids
# double as the keys used throughout arm_kinematics.py (FK/IK) and
# drivers/robot_driver.py.
JOINT_KEY_MAP = {
    "1": "shoulder_pan",
    "2": "shoulder_lift",
    "3": "elbow_flex",
    "4": "wrist_flex",
    "5": "wrist_roll",
}
SEMANTIC_TO_SERVO_ID = {name: servo_id for servo_id, name in JOINT_KEY_MAP.items()}
ARM_SERVO_IDS = list(JOINT_KEY_MAP.keys())

# Safe rest pose (degrees). shoulder_lift here (-105.71) sits outside
# urdf/so101.urdf's own +-100.83deg <limit> tag for joint "2" but inside
# HARDWARE_LIMITS_DEG below - validated by hand on the physical robot, see
# arm_safety.check_pose_against_hardware_limits().
HOME_POSITION_DEG = {
    "shoulder_pan": 0.0,
    "shoulder_lift": -105.71,
    "elbow_flex": 33.63,
    "wrist_flex": 78.68,
    "wrist_roll": 3.82,
    "gripper": 65.75,
}


def load_hardware_limits_deg() -> dict[str, tuple[float, float]]:
    """joint name -> (lower, upper) degrees, from config/joint_limits.yaml."""
    with (CONFIG_DIR / "joint_limits.yaml").open("r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return {name: tuple(bounds) for name, bounds in data["hardware_deg"].items()}


HARDWARE_LIMITS_DEG = load_hardware_limits_deg()
