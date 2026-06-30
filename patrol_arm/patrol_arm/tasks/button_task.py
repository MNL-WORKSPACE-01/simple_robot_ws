"""Button-press task: coarse Hailo-YOLO align -> ArUco-guided pre-target ->
contact -> press -> return home.

Ported from robot_pipeline/button_press_aruco_guided.py, with the SPACE/'c'
human confirmation gates from the original interactive tool replaced by a
short "stable for STABLE_HOLD_FRAMES polls" debounce (robot_pipeline/
auto_button_press_pipeline.py already established this is safe to automate -
the IK-convergence and joint-limit checks are the actual safety net, not the
keypress) since arm_task_server.py runs this unattended from an action goal.
"""
from __future__ import annotations

import math
import time

import numpy as np

from patrol_arm import arm_config, arm_safety
from patrol_arm.tasks.motion_sequences import (
    SearchParams,
    TaskContext,
    run_coarse_search_and_align,
    smooth_move_to_rad,
)

STABLE_HOLD_FRAMES = 2
POLL_SLEEP_SEC = 0.05


def run(
    ctx: TaskContext,
    search_params: SearchParams,
    coarse_align_threshold_x_px: int,
    coarse_align_threshold_y_px: int,
    coarse_align_hold_frames: int,
    pretarget_backoff_m: float,
    press_travel_m: float,
    pretarget_steps: int,
    pretarget_dt: float,
    contact_steps: int,
    contact_dt: float,
    contact_gripper_deg: float,
    probe_tip_offset_local_m: np.ndarray,
    home_steps: int,
    home_dt: float,
) -> tuple[bool, str]:
    """Returns (success, message)."""
    ok, reason = ctx.require_safe_to_act()
    if not ok:
        return False, f"safety gate blocked the task: {reason}"

    ctx.report_stage("searching")
    aligned = run_coarse_search_and_align(
        get_detection=ctx.get_button_detection,
        get_frame_shape=ctx.get_frame_shape,
        move_arm_joints_rad=ctx.move_arm_joints_rad,
        is_cancelled=ctx.is_cancelled,
        params=search_params,
        align_threshold_x_px=coarse_align_threshold_x_px,
        align_threshold_y_px=coarse_align_threshold_y_px,
        align_hold_frames=coarse_align_hold_frames,
        get_handoff_target=ctx.get_aruco_target,
    )
    if not aligned:
        return False, "coarse YOLO alignment failed or was cancelled"

    ctx.report_stage("tracking")
    target = _wait_for_stable_target(ctx)
    if target is None:
        return False, "cancelled while waiting for a stable ArUco lock"

    T_base_target = np.asarray(target["T_base_target"], dtype=np.float64).reshape(4, 4)
    pos_target = T_base_target[:3, 3]
    n_hat = T_base_target[:3, 2]

    q_now = ctx.read_joints_rad()
    q_pretarget, converged, pos_err_cm = ctx.ik_model.solve(
        pos_target + n_hat * pretarget_backoff_m,
        seed_q=q_now,
        tip_offset_local_m=probe_tip_offset_local_m,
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
        return_to_home(ctx, home_steps, home_dt)
        return False, "cancelled during pretarget move"

    ctx.set_gripper_deg(contact_gripper_deg)
    q_contact, converged, pos_err_cm = ctx.ik_model.solve(
        pos_target - n_hat * press_travel_m,
        seed_q=q_pretarget,
        tip_offset_local_m=probe_tip_offset_local_m,
    )
    if not converged:
        return False, f"contact IK did not converge (pos_err={pos_err_cm:.2f}cm)"
    violations = ctx.ik_model.check_joint_limits(q_contact)
    if violations:
        return False, f"contact IK violates joint limits: {violations}"

    ok, reason = ctx.require_safe_to_act()
    if not ok:
        return False, f"safety gate blocked the contact move: {reason}"
    ctx.report_stage("contact")
    if not smooth_move_to_rad(
        ctx.read_joints_rad, ctx.move_arm_joints_rad, q_contact, contact_steps, contact_dt,
        ctx.joint_limits_rad, is_cancelled=ctx.is_cancelled,
    ):
        ctx.report_stage("homing")
        return_to_home(ctx, home_steps, home_dt)
        return False, "cancelled during contact move"

    ctx.report_stage("homing")
    return_to_home(ctx, home_steps, home_dt)
    return True, "button press complete"


def _wait_for_stable_target(ctx: TaskContext) -> dict | None:
    stable_frames = 0
    while True:
        if ctx.is_cancelled():
            return None
        target = ctx.get_aruco_target()
        stable = target is not None and target.get("visible")
        stable_frames = stable_frames + 1 if stable else 0
        if stable_frames >= STABLE_HOLD_FRAMES:
            return target
        time.sleep(POLL_SLEEP_SEC)


def return_to_home(ctx: TaskContext, steps: int, dt: float) -> None:
    """Shared by valve_task.py too - both tasks end the same way."""
    violations = arm_safety.check_pose_against_hardware_limits(arm_config.HOME_POSITION_DEG)
    if violations:
        raise RuntimeError(f"refusing to go home - HOME_POSITION_DEG violates hardware limits: {violations}")

    home_q_rad = {
        servo_id: math.radians(arm_config.HOME_POSITION_DEG[name])
        for servo_id, name in arm_config.JOINT_KEY_MAP.items()
    }
    # Use the hardware-validated limits (not ctx.joint_limits_rad, which is
    # the URDF's narrower IK limits) - HOME_POSITION_DEG's shoulder_lift
    # (-105.71deg) sits outside the URDF tag but inside the hardware table.
    home_limits_rad = {
        servo_id: tuple(math.radians(v) for v in arm_config.HARDWARE_LIMITS_DEG[name])
        for servo_id, name in arm_config.JOINT_KEY_MAP.items()
    }
    ctx.set_gripper_deg(arm_config.HOME_POSITION_DEG["gripper"])
    smooth_move_to_rad(ctx.read_joints_rad, ctx.move_arm_joints_rad, home_q_rad, steps, dt, home_limits_rad)
