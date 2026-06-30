"""Low-level connection to the SO-101 hardware via lerobot's Feetech bus.

Ported from robot_pipeline/robot_server.py (the part that actually talks to
servos over pyserial/lerobot). drivers/robot_driver.py builds the semantic,
URDF-joint-keyed API the rest of the package uses on top of this.
"""
from __future__ import annotations

import os
import threading

import serial.tools.list_ports
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

# configure_motors() bakes in Acceleration=254 (max ramp) by default; restored
# here on connect() in case a previous session left it lowered for a slow,
# contact-safe move (see RobotDriver.set_acceleration).
DEFAULT_ACCELERATION = 254

# udev (99-patrol-arm.rules) pins the SO-101 board's CH340 (1a86:7523) to this
# symlink regardless of which physical hub port it lands on - prefer it over
# guessing from comports() when present.
STABLE_PORT_PATH = "/dev/ttySO101"


def find_port() -> str | None:
    if os.path.exists(STABLE_PORT_PATH):
        return STABLE_PORT_PATH
    ports = list(serial.tools.list_ports.comports())
    return ports[0].device if ports else None


class FeetechAdapter:
    """Owns the single serial connection to the SO-101.

    Only one process may hold this open at a time - arm_driver_node.py is the
    sole owner; everything else talks to the arm through its ROS topics.
    """

    def __init__(self, port: str | None = None):
        self._port = port or find_port()
        if self._port is None:
            raise RuntimeError("No serial port found for the SO-101 (find_port() returned nothing).")
        self._robot = SO101Follower(SO101FollowerConfig(port=self._port))
        self._lock = threading.Lock()

    @property
    def port(self) -> str:
        return self._port

    def connect(self) -> None:
        # Feetech firmware-version reads are noticeably more fragile than the
        # plain per-ID existence ping on this setup; when that read glitches,
        # lerobot aborts the entire connection even though the arm is otherwise
        # usable. Keep the motor-existence handshake, but skip the
        # "all firmware versions must match" assertion here.
        original_assert_same_firmware = self._robot.bus._assert_same_firmware
        self._robot.bus._assert_same_firmware = lambda: None
        try:
            self._robot.connect()
        finally:
            self._robot.bus._assert_same_firmware = original_assert_same_firmware
        self.set_acceleration(DEFAULT_ACCELERATION)

    def disconnect(self) -> None:
        self._robot.disconnect()

    def set_acceleration(self, acceleration: int) -> None:
        """Acceleration (addr 41) is the only register that actually affects
        motion smoothness. SO101 is hard-locked to POSITION mode in
        configure(), so Goal_Velocity (addr 46, VELOCITY-mode only) and
        Goal_Time (addr 44, PWM-mode only) are both ignored by firmware - see
        lerobot's feetech.py OperatingMode enum. Lower this before a contact
        move and restore it to DEFAULT_ACCELERATION afterwards.
        """
        with self._lock:
            for motor in self._robot.bus.motors:
                self._robot.bus.write("Acceleration", motor, int(acceleration))

    def get_observation(self) -> dict[str, float]:
        """{"shoulder_pan.pos": deg, ...} - numpy/torch values coerced to float."""
        with self._lock:
            obs = self._robot.get_observation()
        return {k: float(v) for k, v in obs.items()}

    def send_action(self, action: dict[str, float]) -> None:
        """action: {"shoulder_pan.pos": deg, ...} for any subset of joints."""
        with self._lock:
            self._robot.send_action(action)
