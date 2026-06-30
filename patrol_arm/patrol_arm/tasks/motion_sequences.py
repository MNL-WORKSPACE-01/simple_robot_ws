"""Hardware-agnostic motion primitives shared by button_task.py and valve_task.py.

Consolidates three near-duplicate ease-in-out interpolation implementations
that existed in robot_pipeline (gui_control.py, yolo_action.py,
vision_to_base_move.py) into one, plus the Hailo-YOLO coarse search/align
state machine from yolo_action.py (reused by both tasks to roughly center
their target before the ArUco-guided fine stage takes over).

Nothing here touches hardware or a camera directly - callers (tasks/, via
TaskContext) inject small callables that talk to the rest of the running
node (arm_task_server.py), which is what makes this module independently
testable and keeps it ignorant of ROS.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Callable, Optional

from patrol_arm import arm_config


@dataclass
class TaskContext:
    """Everything button_task.py / valve_task.py need from the running node
    (arm_task_server.py), injected so task logic stays unit-testable and
    doesn't need to know about rclpy, topics, or messages.

    Detection/target getters return the latest cached snapshot from
    arm_perception_node.py's topics, or None if nothing is visible yet -
    tasks must treat None as "not visible right now", not as an error.
    """

    read_joints_rad: Callable[[], dict[str, float]]
    move_arm_joints_rad: Callable[[dict[str, float]], None]
    set_gripper_deg: Callable[[float], None]
    get_button_detection: Callable[[], Optional[dict]]
    get_valve_handle_detection: Callable[[], Optional[dict]]
    get_frame_shape: Callable[[], Optional[tuple[int, int]]]
    get_aruco_target: Callable[[], Optional[dict]]
    get_valve_target: Callable[[], Optional[dict]]
    is_cancelled: Callable[[], bool]
    require_safe_to_act: Callable[[], tuple[bool, str]]
    report_stage: Callable[[str], None]
    joint_limits_rad: dict[str, tuple[float, float]]
    ik_model: object  # arm_kinematics.IKModel


def ease_in_out(t: float) -> float:
    return 3 * t * t - 2 * t * t * t


def compute_paced_steps(
    current_deg: dict[str, float],
    target_deg: dict[str, float],
    max_deg_per_step: float,
    min_steps: int = 10,
    max_steps: int = 2000,
) -> int:
    """Pick a step count so no joint moves more than max_deg_per_step per
    step, regardless of total distance - long moves (return-to-home) need
    more steps than short ones to stay equally smooth."""
    max_delta = 0.0
    for name, target in target_deg.items():
        start = float(current_deg.get(name, target))
        max_delta = max(max_delta, abs(target - start))
    if max_delta <= 0.0:
        return min_steps
    steps = int(math.ceil(max_delta / max_deg_per_step))
    return max(min_steps, min(steps, max_steps))


def smooth_move_to_rad(
    read_joints_rad: Callable[[], dict[str, float]],
    move_arm_joints_rad: Callable[[dict[str, float]], None],
    target_q_rad: dict[str, float],
    steps: int,
    dt: float,
    joint_limits_rad: dict[str, tuple[float, float]],
    is_cancelled: Optional[Callable[[], bool]] = None,
) -> bool:
    """Blocking ease-in-out interpolated move, clamped to joint_limits_rad at
    every step so an out-of-range target can't be reached by overshoot.

    is_cancelled is optional and omitted by return_to_home() on purpose - once
    a task commits to retreating home it should always finish that retreat,
    cancelled or not, rather than leave the arm parked mid-retreat. Pass it
    for moves that approach a target (pretarget/contact/insert) where
    aborting early is the safer choice.

    Returns False if is_cancelled fired before the last step (the arm is
    parked at whatever step it reached, not target_q_rad), True if the move
    ran to completion.
    """
    start_q = read_joints_rad()
    for step in range(1, steps + 1):
        if is_cancelled is not None and is_cancelled():
            return False
        ratio = ease_in_out(step / steps)
        action = {}
        for name, target_val in target_q_rad.items():
            start_val = start_q[name]
            val = start_val + (target_val - start_val) * ratio
            lower, upper = joint_limits_rad[name]
            action[name] = max(lower, min(upper, val))
        move_arm_joints_rad(action)
        time.sleep(dt)
    return True


@dataclass
class SearchParams:
    """Coarse Hailo-YOLO search/align tuning, see config/arm_params.yaml's
    `search` section. Angles are stored in degrees (as authored) and
    converted to radians where the search loop needs them."""

    start_pose_deg: dict[str, float]
    pan_limit_deg: tuple[float, float]
    lift_limit_deg: tuple[float, float]
    pan_sign: float
    lift_sign: float
    scan_pan_limit_deg: float
    scan_speed_deg: float
    lift_wave_deg: float
    scan_sleep_sec: float
    smooth_steps: int
    smooth_dt: float
    track_sleep_sec: float
    lost_frame_threshold: int
    confidence_threshold: float
    pan_gain_far: float
    pan_gain_near: float
    lift_gain_far: float
    lift_gain_near: float
    max_step_far_deg: float
    max_step_near_deg: float
    pan_priority_gate_px: float
    lift_hold_deadband_px: float

    @classmethod
    def from_yaml(cls, data: dict) -> "SearchParams":
        return cls(
            start_pose_deg=dict(data["start_pose_deg"]),
            pan_limit_deg=tuple(data["pan_limit_deg"]),
            lift_limit_deg=tuple(data["lift_limit_deg"]),
            pan_sign=data["pan_sign"],
            lift_sign=data["lift_sign"],
            scan_pan_limit_deg=data["scan_pan_limit_deg"],
            scan_speed_deg=data["scan_speed_deg"],
            lift_wave_deg=data["lift_wave_deg"],
            scan_sleep_sec=data["scan_sleep_sec"],
            smooth_steps=data["smooth_steps"],
            smooth_dt=data["smooth_dt"],
            track_sleep_sec=data["track_sleep_sec"],
            lost_frame_threshold=data["lost_frame_threshold"],
            confidence_threshold=data["confidence_threshold"],
            pan_gain_far=data["pan_gain_far"],
            pan_gain_near=data["pan_gain_near"],
            lift_gain_far=data["lift_gain_far"],
            lift_gain_near=data["lift_gain_near"],
            max_step_far_deg=data["max_step_far_deg"],
            max_step_near_deg=data["max_step_near_deg"],
            pan_priority_gate_px=data["pan_priority_gate_px"],
            lift_hold_deadband_px=data["lift_hold_deadband_px"],
        )


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def run_coarse_search_and_align(
    get_detection: Callable[[], Optional[dict]],
    get_frame_shape: Callable[[], Optional[tuple[int, int]]],
    move_arm_joints_rad: Callable[[dict[str, float]], None],
    is_cancelled: Callable[[], bool],
    params: SearchParams,
    align_threshold_x_px: int,
    align_threshold_y_px: int,
    align_hold_frames: int,
    get_handoff_target: Callable[[], Optional[dict]] | None = None,
) -> bool:
    """Pan/lift-only visual servo: scan left-right until `get_detection()`
    reports the target above confidence_threshold, then proportionally drive
    its bbox center toward the frame center. Returns True once it stays
    within the alignment thresholds for align_hold_frames consecutive polls.
    If get_handoff_target is supplied, a visible fine target also completes
    coarse alignment after the same stability hold because the next stage uses
    that metric target for IK, not the YOLO bbox center.

    get_detection() returns the best detection for one target class as
    {"bbox": {"cx": int, "cy": int}, "confidence": float} or None - the
    caller (button_task.py / valve_task.py) is responsible for picking which
    class and reading it from the latest perception snapshot.

    Ported from yolo_action.py's SEARCH/TRACK state machine + the coarse
    wrapper in yolo_search_then_aruco_contact.py. Only pan ("1") and lift
    ("2") move; the other joints stay pinned at params.start_pose_deg so the
    arm doesn't drift out of the camera's hand-eye calibration pose.
    """
    held_rad = {
        servo_id: math.radians(params.start_pose_deg[name])
        for servo_id, name in arm_config.JOINT_KEY_MAP.items()
        if name not in ("shoulder_pan", "shoulder_lift")
    }

    def send_pose(pan_deg: float, lift_deg: float) -> tuple[float, float]:
        pan_deg = _clamp(pan_deg, *params.pan_limit_deg)
        lift_deg = _clamp(lift_deg, *params.lift_limit_deg)
        action = dict(held_rad)
        action["1"] = math.radians(pan_deg)
        action["2"] = math.radians(lift_deg)
        move_arm_joints_rad(action)
        return pan_deg, lift_deg

    def send_pose_smooth(pan_deg: float, lift_deg: float) -> tuple[float, float]:
        # Fire each interpolated waypoint without reading hardware state back
        # (the original socket protocol didn't guarantee arrival either) -
        # this is a coarse open-loop scan, precision doesn't matter here.
        pan_deg = _clamp(pan_deg, *params.pan_limit_deg)
        lift_deg = _clamp(lift_deg, *params.lift_limit_deg)
        for step in range(1, params.smooth_steps + 1):
            ratio = ease_in_out(step / params.smooth_steps)
            send_pose(
                virtual_pan + (pan_deg - virtual_pan) * ratio,
                commanded_lift + (lift_deg - commanded_lift) * ratio,
            )
            time.sleep(params.smooth_dt)
        return pan_deg, lift_deg

    scan_direction = -1 #탐색 방향 바꾸기
    virtual_pan = params.start_pose_deg["shoulder_pan"]
    initial_lift = params.start_pose_deg["shoulder_lift"]
    commanded_lift = params.start_pose_deg["shoulder_lift"]
    track_frames = 0
    lost_frames = 0
    aligned_frames = 0
    handoff_frames = 0
    state = "SEARCH"

    while True:
        if is_cancelled():
            return False

        if get_handoff_target is not None:
            handoff_target = get_handoff_target()
            if handoff_target is not None and handoff_target.get("visible"):
                handoff_frames += 1
                if handoff_frames >= align_hold_frames:
                    return True
            else:
                handoff_frames = 0

        detection = get_detection()
        confident = detection is not None and detection["confidence"] >= params.confidence_threshold

        if not confident:
            lost_frames += 1
            aligned_frames = 0
            if lost_frames >= params.lost_frame_threshold:
                state = "SEARCH"
                track_frames = 0

                virtual_pan += params.scan_speed_deg * scan_direction
                if virtual_pan > params.scan_pan_limit_deg:
                    virtual_pan, scan_direction = params.scan_pan_limit_deg, -1
                elif virtual_pan < -params.scan_pan_limit_deg:
                    virtual_pan, scan_direction = -params.scan_pan_limit_deg, 1

                next_lift = initial_lift + math.sin(math.radians(virtual_pan * 3.0)) * params.lift_wave_deg
                virtual_pan, commanded_lift = send_pose_smooth(virtual_pan, next_lift)
                time.sleep(params.scan_sleep_sec)
            continue

        lost_frames = 0
        track_frames += 1
        state = "TRACK"

        frame_shape = get_frame_shape()
        if frame_shape is None:
            continue
        frame_h, frame_w = frame_shape
        cx, cy = detection["bbox"]["cx"], detection["bbox"]["cy"]
        pan_error = cx - (frame_w // 2)
        lift_error = cy - (frame_h // 2)
        abs_pan_err, abs_lift_err = abs(pan_error), abs(lift_error)

        if abs_pan_err < align_threshold_x_px and abs_lift_err < align_threshold_y_px:
            aligned_frames += 1
        else:
            aligned_frames = 0
        if aligned_frames >= align_hold_frames:
            return True

        k_pan = params.pan_gain_far if abs_pan_err > 40 else params.pan_gain_near
        k_lift = params.lift_gain_far if abs_lift_err > 40 else params.lift_gain_near
        target_pan = virtual_pan + (params.pan_sign * pan_error * k_pan)
        target_lift = commanded_lift + (params.lift_sign * lift_error * k_lift)

        if abs_pan_err > params.pan_priority_gate_px:
            target_lift = commanded_lift
        elif abs_lift_err <= params.lift_hold_deadband_px:
            target_lift = commanded_lift

        max_step = (
            (0.8 if track_frames <= 3 else params.max_step_far_deg)
            if (abs_pan_err > 100 or abs_lift_err > 100)
            else params.max_step_near_deg
        )
        target_pan = _clamp(target_pan, virtual_pan - max_step, virtual_pan + max_step)
        target_lift = _clamp(target_lift, commanded_lift - max_step, commanded_lift + max_step)

        virtual_pan, commanded_lift = send_pose(target_pan, target_lift)
        time.sleep(params.track_sleep_sec)
