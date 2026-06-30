"""ROS2 node that is the sole owner of the SO-101 serial connection.

Replaces robot_pipeline/robot_server.py's socket(127.0.0.1:9999) server with
proper ROS2 topics:
  - subscribes  patrol_arm/joint_command (sensor_msgs/JointState): name is a
    semantic joint name ("shoulder_pan", ..., "gripper"), position is
    radians. Any subset of joints may be present in one message.
  - subscribes  patrol_arm/emergency_stop (std_msgs/Bool): True latches the
    estop and every joint_command is ignored (logged, not executed) until a
    False is received.
  - publishes   patrol_arm/joint_states (sensor_msgs/JointState) at
    JOINT_STATE_RATE_HZ - all 6 joints, radians.

Only one process may hold the serial port - arm_task_server.py and any other
node talk to the arm exclusively through these topics, never by importing
drivers/ directly.
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from patrol_arm import arm_config, arm_safety
from patrol_arm.drivers.feetech_adapter import FeetechAdapter
from patrol_arm.drivers.robot_driver import RobotDriver

JOINT_STATE_RATE_HZ = 30.0
ALL_JOINT_NAMES = list(arm_config.JOINT_KEY_MAP.values()) + ["gripper"]


class ArmDriverNode(Node):
    def __init__(self):
        super().__init__("arm_driver_node")

        self._estop = arm_safety.EmergencyStop()
        self._adapter = FeetechAdapter()
        self._adapter.connect()
        self._driver = RobotDriver(self._adapter)
        self.get_logger().info(f"connected to SO-101 on {self._adapter.port}")

        # depth=1: a slider-driven GUI can publish far faster than the serial
        # bus can drain commands - keep only the newest target instead of
        # working through a backlog of stale ones (felt as control lag).
        latest_only_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        self._command_sub = self.create_subscription(
            JointState, "patrol_arm/joint_command", self._on_joint_command, latest_only_qos
        )
        self._estop_sub = self.create_subscription(
            Bool, "patrol_arm/emergency_stop", self._on_emergency_stop, 10
        )
        self._state_pub = self.create_publisher(JointState, "patrol_arm/joint_states", 10)
        self._state_timer = self.create_timer(1.0 / JOINT_STATE_RATE_HZ, self._publish_state)

    def _on_emergency_stop(self, msg: Bool) -> None:
        if msg.data:
            self._estop.trigger()
            self.get_logger().warn("emergency stop triggered - ignoring joint commands")
        else:
            self._estop.clear()
            self.get_logger().info("emergency stop cleared")

    def _on_joint_command(self, msg: JointState) -> None:
        if self._estop.is_triggered():
            return

        arm_targets_rad: dict[str, float] = {}
        for name, position in zip(msg.name, msg.position):
            if name == "gripper":
                self._driver.move_joint_deg("gripper", math.degrees(position))
            elif name in arm_config.SEMANTIC_TO_SERVO_ID:
                arm_targets_rad[arm_config.SEMANTIC_TO_SERVO_ID[name]] = position
            else:
                self.get_logger().warn(f"ignoring unknown joint name in joint_command: {name}")

        if arm_targets_rad:
            self._driver.move_arm_joints_rad(arm_targets_rad)

    def _publish_state(self) -> None:
        try:
            state_deg = self._driver.get_state_deg()
        except Exception as exc:
            self.get_logger().warn(f"failed to read joint state: {exc}")
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ALL_JOINT_NAMES
        msg.position = [math.radians(state_deg[name]) for name in ALL_JOINT_NAMES]
        self._state_pub.publish(msg)

    def destroy_node(self) -> bool:
        try:
            self._adapter.disconnect()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArmDriverNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
