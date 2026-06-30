"""PyBullet forward/inverse kinematics for the SO-101 arm.

FKModel turns a live joint reading into T_base_eef for perception's
base<-camera transform chain. IKModel turns a desired gripper-tip position
into joint targets for the staged pre-target/contact moves in
tasks/button_task.py and tasks/valve_task.py. Both load urdf/so101.urdf
headlessly (p.DIRECT) and are independent of the real hardware connection.

Note on orientation: SO101 only has 5 active joints (3 for position + 2 for
pointing direction), so constraining the full target rotation (e.g. matching
an ArUco marker's rotation including roll) frequently made IK fail to
converge. The original development (robot_pipeline/vision_to_base_move.py)
tried that, then a roll-sweep fallback, then disabled both in favour of
solving position-only and letting IK settle on whatever orientation
converges - that is the only mode kept here. Always check the pre-target pose
visually before issuing a contact move.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import pybullet as p

JOINT_NAME_ORDER = ["1", "2", "3", "4", "5"]
EEF_LINK_CANDIDATES = ["gripperframe", "gripper_frame", "gripper_body", "ee_link", "tool0"]


class FKModel:
    """Forward kinematics only."""

    def __init__(self, urdf_path: Path):
        if not urdf_path.exists():
            raise FileNotFoundError(f"URDF not found: {urdf_path}")

        self.client = p.connect(p.DIRECT)
        self.robot_id = p.loadURDF(str(urdf_path), useFixedBase=True, physicsClientId=self.client)

        self.joint_name_to_index: dict[str, int] = {}
        self.link_name_to_index: dict[str, int] = {}
        for i in range(p.getNumJoints(self.robot_id, physicsClientId=self.client)):
            info = p.getJointInfo(self.robot_id, i, physicsClientId=self.client)
            self.joint_name_to_index[info[1].decode("utf-8")] = i
            self.link_name_to_index[info[12].decode("utf-8")] = i

        missing = [n for n in JOINT_NAME_ORDER if n not in self.joint_name_to_index]
        if missing:
            raise KeyError(f"URDF is missing expected joint name(s): {missing}")

        self.eef_link_index = None
        for name in EEF_LINK_CANDIDATES:
            if name in self.link_name_to_index:
                self.eef_link_index = self.link_name_to_index[name]
                break
        if self.eef_link_index is None:
            raise KeyError(f"Could not find an EEF link among candidates: {EEF_LINK_CANDIDATES}")

    def compute_T_base_eef(self, q_by_servo_id: dict[str, float]) -> np.ndarray:
        for servo_id in JOINT_NAME_ORDER:
            joint_index = self.joint_name_to_index[servo_id]
            p.resetJointState(self.robot_id, joint_index, float(q_by_servo_id[servo_id]), physicsClientId=self.client)

        state = p.getLinkState(self.robot_id, self.eef_link_index, computeForwardKinematics=True, physicsClientId=self.client)
        pos = np.asarray(state[4], dtype=np.float64)
        R = np.asarray(p.getMatrixFromQuaternion(state[5], physicsClientId=self.client), dtype=np.float64).reshape(3, 3)

        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = R
        T[:3, 3] = pos
        return T

    def close(self) -> None:
        try:
            p.disconnect(self.client)
        except Exception:
            pass


class IKModel:
    """Separate PyBullet client from FKModel, dedicated to IK solving."""

    def __init__(self, urdf_path: Path):
        self.client = p.connect(p.DIRECT)
        self.robot_id = p.loadURDF(str(urdf_path), useFixedBase=True, physicsClientId=self.client)

        self.joint_name_to_index: dict[str, int] = {}
        self.link_name_to_index: dict[str, int] = {}
        self.movable_joint_names: list[str] = []  # same order calculateInverseKinematics() returns
        self.joint_limits: dict[str, tuple[float, float]] = {}

        for i in range(p.getNumJoints(self.robot_id, physicsClientId=self.client)):
            info = p.getJointInfo(self.robot_id, i, physicsClientId=self.client)
            name = info[1].decode("utf-8")
            self.joint_name_to_index[name] = i
            self.link_name_to_index[info[12].decode("utf-8")] = i
            if info[2] != p.JOINT_FIXED:
                self.movable_joint_names.append(name)
                self.joint_limits[name] = (float(info[8]), float(info[9]))

        if "gripperframe" not in self.link_name_to_index:
            raise KeyError("URDF is missing the 'gripperframe' link.")
        self.eef_link_index = self.link_name_to_index["gripperframe"]

    def set_joint_state(self, q_by_servo_id: dict[str, float]) -> None:
        for servo_id, val in q_by_servo_id.items():
            p.resetJointState(self.robot_id, self.joint_name_to_index[servo_id], float(val), physicsClientId=self.client)

    def solve(
        self,
        target_pos_m: np.ndarray,
        seed_q: dict[str, float],
        max_outer_iters: int = 50,
        pos_tol_m: float = 0.002,
        tip_offset_local_m: np.ndarray | None = None,
    ) -> tuple[dict[str, float], bool, float]:
        """Position-only IK with a fixed-point correction for a tool-tip offset.

        Returns (q_by_servo_id, converged, pos_err_cm).

        tip_offset_local_m: gripperframe origin -> physical contact point,
        expressed in gripperframe's *local* frame (not base frame), so it
        stays correct regardless of which way the gripper is pointing. Each
        outer iteration re-derives the gripperframe target as
        target_pos_m - R_estimate @ tip_offset, with R_estimate updated from
        the previous iteration's actual FK rotation (fixed-point iteration).
        """
        tip_offset = (
            np.zeros(3, dtype=np.float64) if tip_offset_local_m is None else np.asarray(tip_offset_local_m, dtype=np.float64)
        )
        self.set_joint_state(seed_q)

        q_result = dict(seed_q)
        pos_err_m = float("inf")

        state0 = p.getLinkState(self.robot_id, self.eef_link_index, computeForwardKinematics=True, physicsClientId=self.client)
        R_estimate = np.asarray(p.getMatrixFromQuaternion(state0[5], physicsClientId=self.client), dtype=np.float64).reshape(3, 3)

        for _ in range(max_outer_iters):
            gripperframe_target_pos = target_pos_m - R_estimate @ tip_offset

            ik_result = p.calculateInverseKinematics(
                self.robot_id,
                self.eef_link_index,
                gripperframe_target_pos.tolist(),
                maxNumIterations=200,
                residualThreshold=1e-5,
                physicsClientId=self.client,
            )
            if len(ik_result) != len(self.movable_joint_names):
                raise RuntimeError(
                    f"IK result length ({len(ik_result)}) != movable joint count "
                    f"({len(self.movable_joint_names)}) - did the URDF change?"
                )

            full = dict(zip(self.movable_joint_names, ik_result))
            q_result = {sid: float(full[sid]) for sid in JOINT_NAME_ORDER}
            self.set_joint_state(q_result)

            state = p.getLinkState(self.robot_id, self.eef_link_index, computeForwardKinematics=True, physicsClientId=self.client)
            achieved_pos_eef = np.asarray(state[4], dtype=np.float64)
            achieved_R = np.asarray(p.getMatrixFromQuaternion(state[5], physicsClientId=self.client), dtype=np.float64).reshape(3, 3)
            R_estimate = achieved_R

            achieved_tip_pos = achieved_pos_eef + achieved_R @ tip_offset
            pos_err_m = float(np.linalg.norm(achieved_tip_pos - target_pos_m))

            if pos_err_m <= pos_tol_m:
                return q_result, True, pos_err_m * 100.0

        return q_result, False, pos_err_m * 100.0

    def solve_position_only_diag(
        self,
        target_pos_m: np.ndarray,
        seed_q: dict[str, float],
        max_outer_iters: int = 50,
        pos_tol_m: float = 0.002,
    ) -> tuple[bool, float]:
        """Diagnostic only: solve with zero tip offset to check whether the
        raw target position is reachable at all (used to tell the operator
        "move the marker closer" vs. some other IK failure)."""
        self.set_joint_state(seed_q)
        pos_err_m = float("inf")

        for _ in range(max_outer_iters):
            ik_result = p.calculateInverseKinematics(
                self.robot_id,
                self.eef_link_index,
                target_pos_m.tolist(),
                maxNumIterations=200,
                residualThreshold=1e-5,
                physicsClientId=self.client,
            )
            full = dict(zip(self.movable_joint_names, ik_result))
            q = {sid: float(full[sid]) for sid in JOINT_NAME_ORDER}
            self.set_joint_state(q)

            state = p.getLinkState(self.robot_id, self.eef_link_index, computeForwardKinematics=True, physicsClientId=self.client)
            pos_err_m = float(np.linalg.norm(np.asarray(state[4]) - target_pos_m))
            if pos_err_m <= pos_tol_m:
                return True, pos_err_m * 100.0

        return False, pos_err_m * 100.0

    def check_joint_limits(self, q_by_servo_id: dict[str, float]) -> list[str]:
        """Names of joints (with values) that fall outside the URDF limits."""
        violations = []
        for name, val in q_by_servo_id.items():
            lower, upper = self.joint_limits[name]
            if val < lower or val > upper:
                violations.append(f"{name}: {val:.4f} not in [{lower:.4f}, {upper:.4f}]")
        return violations

    def close(self) -> None:
        try:
            p.disconnect(self.client)
        except Exception:
            pass
