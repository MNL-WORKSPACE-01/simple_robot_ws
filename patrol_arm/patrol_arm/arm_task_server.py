"""ROS2 action server: runs one button-press or valve-rotate task end to end.

Ported from robot_pipeline/arm_task_server.py / auto_button_press_pipeline.py
(run_auto_button_pipeline/run_auto_valve_pipeline/run_pipeline_request_loop),
replacing the manual stdin "1=button, 2=valve" request loop with a proper
ArmTask action goal. The actual task logic lives in tasks/button_task.py and
tasks/valve_task.py - this node's job is wiring: load config, cache the
latest perception/joint_state/vehicle-status messages, and turn that into
the TaskContext callables those modules expect.

Commands reach the arm only through patrol_arm/joint_command, read by
arm_driver_node.py - this node never touches the serial port directly, so it
can run on a different machine/process from the hardware owner.

Concurrency note: the action's execute_callback blocks for the whole task
duration (many seconds), so it runs on its own MutuallyExclusiveCallbackGroup
while the perception/joint_state/cmd_vel subscriptions run on a separate
one - both spun by a MultiThreadedExecutor in main(). Without this split, a
single-threaded executor would freeze incoming sensor updates for the entire
task, starving the very state the task loop reads.
"""
from __future__ import annotations

import json
import math
import threading
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

from patrol_arm import arm_config, arm_safety
from patrol_arm.action import ArmTask
from patrol_arm.arm_kinematics import IKModel
from patrol_arm.tasks import button_task, valve_task
from patrol_arm.tasks.motion_sequences import SearchParams, TaskContext

VEHICLE_STOPPED_LINEAR_TOL = 0.02   # m/s
VEHICLE_STOPPED_ANGULAR_TOL = 0.02  # rad/s
VEHICLE_STATUS_STALE_SEC = 2.0
GRIPPER_SETTLE_SEC = 0.6


def _load_yaml(name: str) -> dict:
    with (arm_config.CONFIG_DIR / name).open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


class ArmTaskServer(Node):
    def __init__(self):
        super().__init__("arm_task_server")

        self._params = _load_yaml("arm_params.yaml")
        calibration = _load_yaml("arm_calibration.yaml")
        self._probe_tip_offset_local_m = np.asarray(calibration["probe_tip_offset_local_cm"], dtype=np.float64) / 100.0
        self._valve_tip_offset_local_m = np.asarray(calibration["valve_tip_offset_local_cm"], dtype=np.float64) / 100.0

        self._ik_model = IKModel(arm_config.URDF_PATH)
        self._estop = arm_safety.EmergencyStop()
        self._vehicle_gate = arm_safety.VehicleStopGate()
        self._cancelled = threading.Event()

        self._latest_joint_state: dict[str, float] | None = None  # semantic name -> rad
        self._latest_detections: dict | None = None
        self._last_detection_center: dict[int, tuple[float, float]] = {}  # class_id -> (cx, cy)
        self._latest_aruco_target: dict | None = None
        self._latest_valve_target: dict | None = None
        self._last_cmd_vel_time: float | None = None
        self._last_cmd_vel_stopped: bool | None = None
        self._last_odom_time: float | None = None
        self._last_odom_stopped: bool | None = None

        sub_group = MutuallyExclusiveCallbackGroup()
        action_group = MutuallyExclusiveCallbackGroup()

        self.create_subscription(JointState, "patrol_arm/joint_states", self._on_joint_state, 10, callback_group=sub_group)
        self.create_subscription(String, "patrol_arm/detections", self._on_detections, 10, callback_group=sub_group)
        self.create_subscription(String, "patrol_arm/aruco_target", self._on_aruco_target, 10, callback_group=sub_group)
        self.create_subscription(String, "patrol_arm/valve_target", self._on_valve_target, 10, callback_group=sub_group)
        # Prefer actual base velocity from odometry. cmd_vel is only a fallback
        # for setups where odometry is not running yet; a stopped cmd_vel may
        # go quiet after the robot stops, so it must not become "moving" just
        # because no new zero command arrived.
        self.create_subscription(Odometry, "/odometry/filtered", self._on_filtered_odom, 10, callback_group=sub_group)
        self.create_subscription(Odometry, "/wheel_odom", self._on_wheel_odom, 10, callback_group=sub_group)
        self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10, callback_group=sub_group)
        self.create_subscription(Bool, "patrol_arm/emergency_stop", self._on_emergency_stop, 10, callback_group=sub_group)

        self._command_pub = self.create_publisher(JointState, "patrol_arm/joint_command", 10)

        self._action_server = ActionServer(
            self, ArmTask, "arm_task",
            execute_callback=self._execute,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=action_group,
        )
        self._stale_check_timer = self.create_timer(0.2, self._check_vehicle_status_staleness, callback_group=sub_group)

    # -- subscriptions ----------------------------------------------------
    def _on_joint_state(self, msg: JointState) -> None:
        self._latest_joint_state = dict(zip(msg.name, msg.position))

    def _on_detections(self, msg: String) -> None:
        self._latest_detections = json.loads(msg.data)

    def _on_aruco_target(self, msg: String) -> None:
        self._latest_aruco_target = json.loads(msg.data)

    def _on_valve_target(self, msg: String) -> None:
        self._latest_valve_target = json.loads(msg.data)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_cmd_vel_stopped = self._twist_is_stopped(msg)
        self._last_cmd_vel_time = time.monotonic()
        self._update_vehicle_gate()

    def _on_filtered_odom(self, msg: Odometry) -> None:
        self._on_odom(msg)

    def _on_wheel_odom(self, msg: Odometry) -> None:
        # Used as fallback when /odometry/filtered is not active. If both are
        # active this still reports the same base velocity class for the gate.
        self._on_odom(msg)

    def _on_odom(self, msg: Odometry) -> None:
        self._last_odom_stopped = self._twist_is_stopped(msg.twist.twist)
        self._last_odom_time = time.monotonic()
        self._update_vehicle_gate()

    def _twist_is_stopped(self, twist: Twist) -> bool:
        return (
            abs(twist.linear.x) <= VEHICLE_STOPPED_LINEAR_TOL
            and abs(twist.linear.y) <= VEHICLE_STOPPED_LINEAR_TOL
            and abs(twist.angular.z) <= VEHICLE_STOPPED_ANGULAR_TOL
        )

    def _on_emergency_stop(self, msg: Bool) -> None:
        if msg.data:
            self._estop.trigger()
        else:
            self._estop.clear()

    def _check_vehicle_status_staleness(self) -> None:
        self._update_vehicle_gate()

    def _update_vehicle_gate(self) -> None:
        now = time.monotonic()
        if self._last_odom_time is not None and now - self._last_odom_time <= VEHICLE_STATUS_STALE_SEC:
            self._vehicle_gate.update(self._last_odom_stopped is True)
            return
        if self._last_cmd_vel_stopped is not None:
            self._vehicle_gate.update(self._last_cmd_vel_stopped is True)

    # -- TaskContext glue ---------------------------------------------------
    def _read_joints_rad(self) -> dict[str, float]:
        if self._latest_joint_state is None:
            raise RuntimeError("no patrol_arm/joint_states received yet from arm_driver_node")
        return {
            servo_id: self._latest_joint_state[name]
            for servo_id, name in arm_config.JOINT_KEY_MAP.items()
        }

    def _move_arm_joints_rad(self, targets: dict[str, float]) -> None:
        msg = JointState()
        msg.name = [arm_config.JOINT_KEY_MAP[servo_id] for servo_id in targets]
        msg.position = list(targets.values())
        self._command_pub.publish(msg)

    def _set_gripper_deg(self, deg: float) -> None:
        msg = JointState()
        msg.name = ["gripper"]
        msg.position = [math.radians(deg)]
        self._command_pub.publish(msg)
        time.sleep(GRIPPER_SETTLE_SEC)

    def _best_detection(self, class_id: int) -> dict | None:
        """Picks the highest-confidence candidate, except once a target has
        been locked it instead prefers whichever candidate is closest to
        where it was last tick. Without this, two same-class candidates with
        close/flickering confidences (seen in practice for valve_handle: a
        real box and a false positive) make the visual servo loop chase
        whichever one currently wins by a hair, oscillating left-right
        instead of converging on one."""
        if self._latest_detections is None:
            return None
        candidates = [d for d in self._latest_detections["detections"] if d["class_id"] == class_id]
        if not candidates:
            self._last_detection_center.pop(class_id, None)
            return None

        prev_center = self._last_detection_center.get(class_id)
        if prev_center is not None and len(candidates) > 1:
            prev_cx, prev_cy = prev_center
            best = min(
                candidates,
                key=lambda d: (d["bbox"]["cx"] - prev_cx) ** 2 + (d["bbox"]["cy"] - prev_cy) ** 2,
            )
        else:
            best = max(candidates, key=lambda d: d["confidence"])

        self._last_detection_center[class_id] = (best["bbox"]["cx"], best["bbox"]["cy"])
        return {"bbox": best["bbox"], "confidence": best["confidence"]}

    def _get_frame_shape(self) -> tuple[int, int] | None:
        if self._latest_detections is None:
            return None
        return tuple(self._latest_detections["frame_shape"])

    def _make_context(self, goal_handle) -> TaskContext:
        def report_stage(stage: str) -> None:
            feedback = ArmTask.Feedback()
            feedback.stage = stage
            goal_handle.publish_feedback(feedback)

        return TaskContext(
            read_joints_rad=self._read_joints_rad,
            move_arm_joints_rad=self._move_arm_joints_rad,
            set_gripper_deg=self._set_gripper_deg,
            get_button_detection=lambda: self._best_detection(0),
            get_valve_handle_detection=lambda: self._best_detection(2),
            get_frame_shape=self._get_frame_shape,
            get_aruco_target=lambda: self._latest_aruco_target,
            get_valve_target=lambda: self._latest_valve_target,
            is_cancelled=self._cancelled.is_set,
            require_safe_to_act=lambda: arm_safety.require_safe_to_act(self._estop, self._vehicle_gate),
            report_stage=report_stage,
            joint_limits_rad=self._ik_model.joint_limits,
            ik_model=self._ik_model,
        )

    # -- action server ------------------------------------------------------
    def _on_goal(self, goal_request) -> GoalResponse:
        if goal_request.task_type not in ("button", "valve"):
            self.get_logger().warn(f"rejecting unknown task_type={goal_request.task_type!r}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle) -> CancelResponse:
        self._cancelled.set()
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        self._cancelled.clear()
        self._last_detection_center.clear()
        ctx = self._make_context(goal_handle)
        search_params = SearchParams.from_yaml(self._params["search"])
        motion = self._params["motion"]
        task_type = goal_handle.request.task_type

        if task_type == "button":
            button_cfg = self._params["button"]
            success, message = button_task.run(
                ctx, search_params,
                coarse_align_threshold_x_px=button_cfg["coarse_align_threshold_x_px"],
                coarse_align_threshold_y_px=button_cfg["coarse_align_threshold_y_px"],
                coarse_align_hold_frames=button_cfg["coarse_align_hold_frames"],
                pretarget_backoff_m=button_cfg["prepress_backoff_m"],
                press_travel_m=button_cfg["press_travel_m"],
                pretarget_steps=motion["pretarget_steps"],
                pretarget_dt=motion["pretarget_dt"],
                contact_steps=motion["contact_steps"],
                contact_dt=motion["contact_dt"],
                contact_gripper_deg=motion["contact_gripper_deg"],
                probe_tip_offset_local_m=self._probe_tip_offset_local_m,
                home_steps=motion["home_steps"],
                home_dt=motion["home_dt"],
            )
        else:
            valve_cfg = self._params["valve"]
            success, message = valve_task.run(
                ctx, search_params,
                coarse_align_threshold_x_px=valve_cfg["coarse_align_threshold_x_px"],
                coarse_align_threshold_y_px=valve_cfg["coarse_align_threshold_y_px"],
                coarse_align_hold_frames=valve_cfg["coarse_align_hold_frames"],
                preinsert_backoff_m=valve_cfg["preinsert_backoff_m"],
                insert_travel_m=valve_cfg["insert_travel_m"],
                grip_insert_gripper_deg=valve_cfg["grip_insert_gripper_deg"],
                pretarget_steps=motion["pretarget_steps"],
                pretarget_dt=motion["pretarget_dt"],
                contact_steps=motion["contact_steps"],
                contact_dt=motion["contact_dt"],
                valve_tip_offset_local_m=self._valve_tip_offset_local_m,
                rotate_deg=valve_cfg["rotate_deg"],
                rotate_steps=valve_cfg["rotate_steps"],
                rotate_dt=valve_cfg["rotate_dt"],
                home_steps=motion["home_steps"],
                home_dt=motion["home_dt"],
            )

        result = ArmTask.Result()
        if self._cancelled.is_set():
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        result.success = success
        result.message = message
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArmTaskServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
