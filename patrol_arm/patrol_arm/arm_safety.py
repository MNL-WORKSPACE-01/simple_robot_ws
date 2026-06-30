"""Safety gates: hardware joint limits, emergency stop, vehicle-stopped check.

arm_kinematics.IKModel.check_joint_limits() already rejects any IK solution
that falls outside the URDF's own <limit> tags - that check is purely about
"is this pose physically reachable". This module is the second, independent
layer: hardware-validated limits (wider/narrower than the URDF on some
joints, see config/joint_limits.yaml) for poses that don't go through IK
(e.g. the fixed HOME_POSITION_DEG), plus the two external gates a task must
pass before it is allowed to start a contact move:

  - emergency stop: a hard "stop everything" latch, set by a topic
    subscription in arm_driver_node.py.
  - vehicle-stopped: patrol_arm rides on a mobile base: contact tasks
    (pressing a button, inserting into a valve) must not run while the base
    is moving. Fed by whichever node subscribes to the base's velocity/status
    topic (see arm_task_server.py).
"""
from __future__ import annotations

import threading

from patrol_arm import arm_config


def check_pose_against_hardware_limits(pose_deg: dict[str, float]) -> list[str]:
    """Names of joints (with values) in pose_deg that fall outside
    config/joint_limits.yaml's hardware_deg table."""
    violations = []
    for name, deg in pose_deg.items():
        lower, upper = arm_config.HARDWARE_LIMITS_DEG[name]
        if deg < lower or deg > upper:
            violations.append(f"{name}: {deg:.2f}deg not in [{lower}, {upper}]")
    return violations


class EmergencyStop:
    """Thread-safe latch. Once tripped, stays tripped until clear()."""

    def __init__(self):
        self._lock = threading.Lock()
        self._triggered = False

    def trigger(self) -> None:
        with self._lock:
            self._triggered = True

    def clear(self) -> None:
        with self._lock:
            self._triggered = False

    def is_triggered(self) -> bool:
        with self._lock:
            return self._triggered


class VehicleStopGate:
    """Tracks whether the patrol base is currently stopped.

    Defaults to "not safe" (stopped=None) until a status update actually
    arrives - an arm task should never assume the base is stationary just
    because it hasn't heard otherwise.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._stopped: bool | None = None

    def update(self, stopped: bool) -> None:
        with self._lock:
            self._stopped = stopped

    def is_stopped(self) -> bool:
        with self._lock:
            return self._stopped is True


def require_safe_to_act(estop: EmergencyStop, vehicle_gate: VehicleStopGate) -> tuple[bool, str]:
    """Call before starting any contact move (press, insert, rotate).
    Returns (ok, reason) - reason is empty when ok is True."""
    if estop.is_triggered():
        return False, "emergency stop is active"
    if not vehicle_gate.is_stopped():
        return False, "vehicle is not confirmed stopped"
    return True, ""
