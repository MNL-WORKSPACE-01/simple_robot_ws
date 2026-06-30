"""Semantic, URDF-joint-keyed driver on top of FeetechAdapter.

Replaces robot_pipeline/robot.py's socket(127.0.0.1:9999) client. With the
hardware now owned in-process by arm_driver_node.py, there is no separate
server process to talk to over a socket - this class calls FeetechAdapter
directly and is what arm_driver_node.py wraps with ROS topics for everyone
else (tasks/, arm_task_server.py) to use.
"""
from __future__ import annotations

import math
import time

from patrol_arm import arm_config
from patrol_arm.drivers.feetech_adapter import FeetechAdapter


class RobotDriver:
    def __init__(self, adapter: FeetechAdapter):
        self._adapter = adapter

    def read_arm_joints_rad(self) -> dict[str, float]:
        """{"1": rad, ..., "5": rad} for the 5 IK-relevant joints."""
        obs = self._adapter.get_observation()
        return {
            servo_id: math.radians(obs[f"{name}.pos"])
            for servo_id, name in arm_config.JOINT_KEY_MAP.items()
        }

    def get_state_deg(self) -> dict[str, float]:
        """{"shoulder_pan": deg, ..., "gripper": deg} - all 6 joints."""
        names = list(arm_config.JOINT_KEY_MAP.values()) + ["gripper"]
        obs = self._adapter.get_observation()
        return {name: obs[f"{name}.pos"] for name in names}

    def move_arm_joints_rad(self, targets: dict[str, float]) -> None:
        """targets: {"1": rad, ...} for any subset of the 5 IK joints."""
        action = {
            f"{arm_config.JOINT_KEY_MAP[servo_id]}.pos": round(math.degrees(value), 2)
            for servo_id, value in targets.items()
        }
        self._adapter.send_action(action)

    def move_joint_deg(self, joint_name: str, deg: float) -> None:
        """joint_name: semantic name, e.g. "gripper" or "shoulder_pan"."""
        self._adapter.send_action({f"{joint_name}.pos": round(deg, 2)})

    def set_gripper_deg(self, deg: float, settle_sec: float = 0.6) -> None:
        self.move_joint_deg("gripper", deg)
        time.sleep(settle_sec)
