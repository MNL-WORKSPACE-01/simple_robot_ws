"""Valve task: coarse Hailo-YOLO align -> ArUco-plane-guided insert -> rotate
once -> return home.

Ported from robot_pipeline/button_press_aruco_guided.py's
run_valve_hole_contact()/valve_rotate_action(). Per the original comment
("후퇴는 안 해도 된다, 한번에 돌린다" - no retreat needed, rotate in one go),
this is the simplified single-rotation version, not yolo_action.py's
retreat/re-insert/repeat variant (that one belongs to the dead
ik_solver.py-based pipeline that never made it into this repo).

The marker glued to the valve is only used for its plane (position + normal)
and on-screen position; the actual insertion point is the nearest dark hole
Hailo's valve_handle bbox contains, projected onto that plane -
arm_perception_node.py resolves both into ctx.get_valve_target()'s
target_base_xyz/plane_normal_base_xyz so this module stays free of any raw
pixel/frame handling.
"""
from __future__ import annotations

import math
import time

import numpy as np

from patrol_arm.tasks import button_task
from patrol_arm.tasks.motion_sequences import (
    SearchParams,
    TaskContext,
    run_coarse_search_and_align,
    smooth_move_to_rad,
)

STABLE_HOLD_FRAMES = 15
POLL_SLEEP_SEC = 0.05


def run(
    ctx: TaskContext,
    search_params: SearchParams,
    coarse_align_threshold_x_px: int,
    coarse_align_threshold_y_px: int,
    coarse_align_hold_frames: int,
    preinsert_backoff_m: float,
    insert_travel_m: float,
    grip_insert_gripper_deg: float,
    pretarget_steps: int,
    pretarget_dt: float,
    contact_steps: int,
    contact_dt: float,
    valve_tip_offset_local_m: np.ndarray,
    rotate_deg: float,
    rotate_steps: int,
    rotate_dt: float,
    home_steps: int,
    home_dt: float,
) -> tuple[bool, str]:
    """Returns (success, message)."""
    ok, reason = ctx.require_safe_to_act()
    if not ok:
        return False, f"safety gate blocked the task: {reason}"

    ctx.report_stage("searching")
    aligned = run_coarse_search_and_align(
        get_detection=ctx.get_valve_handle_detection,
        get_frame_shape=ctx.get_frame_shape,
        move_arm_joints_rad=ctx.move_arm_joints_rad,
        is_cancelled=ctx.is_cancelled,
        params=search_params,
        align_threshold_x_px=coarse_align_threshold_x_px,
        align_threshold_y_px=coarse_align_threshold_y_px,
        align_hold_frames=coarse_align_hold_frames,
        get_handoff_target=ctx.get_valve_target,
    )
    if not aligned:
        return False, "coarse YOLO alignment failed or was cancelled"

    ctx.report_stage("tracking")
    target = _wait_for_stable_target(ctx)
    if target is None:
        return False, "cancelled while waiting for a stable valve-hole lock"

    pos_target = np.asarray(target["target_base_xyz"], dtype=np.float64)
    plane_normal = np.asarray(target["plane_normal_base_xyz"], dtype=np.float64)
    plane_normal = plane_normal / np.linalg.norm(plane_normal)

    q_now = ctx.read_joints_rad()
    q_pretarget, converged, pos_err_cm = ctx.ik_model.solve(
        pos_target + plane_normal * preinsert_backoff_m,
        seed_q=q_now,
        tip_offset_local_m=valve_tip_offset_local_m,
    )
    if not converged:
        return False, f"pre-target IK did not converge (pos_err={pos_err_cm:.2f}cm)"
    violations = ctx.ik_model.check_joint_limits(q_pretarget)
    if violations:
        return False, f"pre-target IK violates joint limits: {violations}"

    ok, reason = ctx.require_safe_to_act()
    if not ok:
        return False, f"safety gate blocked the pre-target move: {reason}"
    ctx.report_stage("pretarget")
    if not smooth_move_to_rad(
        ctx.read_joints_rad, ctx.move_arm_joints_rad, q_pretarget, pretarget_steps, pretarget_dt,
        ctx.joint_limits_rad, is_cancelled=ctx.is_cancelled,
    ):
        ctx.report_stage("homing")
        button_task.return_to_home(ctx, home_steps, home_dt)
        return False, "cancelled during pretarget move"

    ctx.set_gripper_deg(grip_insert_gripper_deg)
    q_contact, converged, pos_err_cm = ctx.ik_model.solve(
        pos_target - plane_normal * insert_travel_m,
        seed_q=q_pretarget,
        tip_offset_local_m=valve_tip_offset_local_m,
    )
    if not converged:
        return False, f"insert IK did not converge (pos_err={pos_err_cm:.2f}cm)"
    violations = ctx.ik_model.check_joint_limits(q_contact)
    if violations:
        return False, f"insert IK violates joint limits: {violations}"

    ok, reason = ctx.require_safe_to_act()
    if not ok:
        return False, f"safety gate blocked the insert move: {reason}"
    ctx.report_stage("contact")
    if not smooth_move_to_rad(
        ctx.read_joints_rad, ctx.move_arm_joints_rad, q_contact, contact_steps, contact_dt,
        ctx.joint_limits_rad, is_cancelled=ctx.is_cancelled,
    ):
        ctx.report_stage("homing")
        button_task.return_to_home(ctx, home_steps, home_dt)
        return False, "cancelled during insert move"

    ctx.report_stage("rotating")
    _rotate(ctx, q_contact, rotate_deg, rotate_steps, rotate_dt)

    ctx.report_stage("homing")
    button_task.return_to_home(ctx, home_steps, home_dt)
    return True, "valve rotate complete"


def _wait_for_stable_target(ctx: TaskContext) -> dict | None:
    stable_frames = 0
    while True:
        if ctx.is_cancelled():
            return None
        target = ctx.get_valve_target()
        stable = target is not None and target.get("visible")
        stable_frames = stable_frames + 1 if stable else 0
        if stable_frames >= STABLE_HOLD_FRAMES:
            return target
        time.sleep(POLL_SLEEP_SEC)


def _rotate(ctx: TaskContext, q_contact: dict[str, float], rotate_deg: float, rotate_steps: int, rotate_dt: float) -> None:
    """wrist_roll (servo "5") only - no retreat/re-insert repeat."""
    q_rotated = dict(q_contact)
    q_rotated["5"] = q_contact["5"] + math.radians(rotate_deg)

    violations = ctx.ik_model.check_joint_limits(q_rotated)
    if violations:
        raise RuntimeError(f"valve rotate would violate joint limits: {violations}")

    smooth_move_to_rad(ctx.read_joints_rad, ctx.move_arm_joints_rad, q_rotated, rotate_steps, rotate_dt, ctx.joint_limits_rad)
