#!/usr/bin/env python3
import os
import select
import sys
import termios
import time
import tty
import traceback

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy


HELP = """
=========================================
  WASD 조향 제어
=========================================
  W / S : 전진 / 후진 유지
  A / D : 좌회전 / 우회전 조향 누적
  X     : 조향 중립
  Space : 속도 정지, 조향 유지
  1 ~ 5 : 속도 레벨 변경
  Q     : 종료
=========================================
"""

SPEED_LEVELS = {
    '1': 0.10,
    '2': 0.18,
    '3': 0.25,
    '4': 0.35,
    '5': 0.45,
}

ANGULAR_MAX_LEFT = 0.70
ANGULAR_MAX_RIGHT = -0.40
STEER_STEP = 0.06
# Teleop only needs to keep the serial bridge watchdog alive and feel immediate.
# 20 Hz is enough for manual driving and cuts terminal/ROS work versus 30 Hz.
PUBLISH_HZ = 20.0
STATUS_HZ = 1.0


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


class WasdTeleop(Node):
    def __init__(self) -> None:
        super().__init__('wasd_teleop')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_teleop')
        # Keep teleop input responsive even if the motor bridge is busy or restarts.
        # For velocity commands we only care about the newest sample.
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.pub = self.create_publisher(Twist, self.get_parameter('cmd_vel_topic').value, qos)
        self.speed = SPEED_LEVELS['1']
        self.direction = 0.0
        self.steer = 0.0
        self._twist = Twist()
        self._publish_count = 0

    def handle_key(self, key: str) -> bool:
        key = key.lower()
        if key in ('q', '\x03'):
            return False
        if key in SPEED_LEVELS:
            self.speed = SPEED_LEVELS[key]
        elif key == 'w':
            self.direction = 1.0
        elif key == 's':
            self.direction = -1.0
        elif key == 'a':
            self.steer = _clamp(self.steer + STEER_STEP, ANGULAR_MAX_RIGHT, ANGULAR_MAX_LEFT)
        elif key == 'd':
            self.steer = _clamp(self.steer - STEER_STEP, ANGULAR_MAX_RIGHT, ANGULAR_MAX_LEFT)
        elif key == 'x':
            self.steer = 0.0
        elif key == ' ':
            self.direction = 0.0
        return True

    def publish_cmd(self) -> None:
        self._twist.linear.x = self.direction * self.speed
        self._twist.angular.z = self.steer
        self.pub.publish(self._twist)
        self._publish_count += 1

    def stop(self) -> None:
        self.pub.publish(Twist())

    def status(self) -> str:
        return (
            f"\r속도: {self.direction * self.speed:+.3f} m/s  |  "
            f"조향: {self.steer:+.2f} rad/s  |  "
            f"속도레벨: {self.speed:.2f}  |  "
            f"pub: {self._publish_count}    "
        )


def _configure_terminal(fd: int) -> tuple[list, bool]:
    settings = termios.tcgetattr(fd)
    was_blocking = os.get_blocking(fd)
    tty.setraw(fd)
    raw = termios.tcgetattr(fd)
    raw[0] &= ~(termios.IXON | termios.IXOFF | termios.IXANY)
    raw[3] &= ~(termios.ECHO | termios.ICANON)
    termios.tcsetattr(fd, termios.TCSADRAIN, raw)
    os.set_blocking(fd, False)
    return settings, was_blocking


def _read_key(fd: int) -> str | None:
    try:
        data = os.read(fd, 1)
    except BlockingIOError:
        return None
    except OSError:
        return None
    if not data:
        return None
    return data.decode('utf-8', errors='ignore')


def _drain_keys(fd: int) -> list[str]:
    keys = []
    while True:
        key = _read_key(fd)
        if key is None:
            return keys
        keys.append(key)


def main() -> None:
    if not sys.stdin.isatty():
        print('wasd_teleop must be run from an interactive terminal.', file=sys.stderr)
        return

    rclpy.init()
    node = WasdTeleop()
    fd = sys.stdin.fileno()
    settings = termios.tcgetattr(fd)
    was_blocking = True

    period = 1.0 / PUBLISH_HZ
    status_period = 1.0 / STATUS_HZ
    next_publish = time.monotonic()
    next_status = time.monotonic()

    print(HELP)
    try:
        settings, was_blocking = _configure_terminal(fd)
        while rclpy.ok():
            now = time.monotonic()

            # Sleep inside select until either a key arrives or the next publish
            # deadline is due. This avoids a busy loop while keeping input latency
            # below one publish period.
            timeout = max(0.0, min(next_publish, next_status) - now)
            readable, _, _ = select.select([fd], [], [], timeout)
            if readable:
                for key in _drain_keys(fd):
                    if not node.handle_key(key):
                        raise KeyboardInterrupt
                sys.stdout.write(node.status())
                sys.stdout.flush()
                now = time.monotonic()

            if now >= next_publish:
                node.publish_cmd()
                next_publish += period
                if next_publish < now - period:
                    next_publish = now + period

            if now >= next_status:
                sys.stdout.write(node.status())
                sys.stdout.flush()
                next_status = now + status_period
    except KeyboardInterrupt:
        pass
    except BaseException:
        print('\nwasd_teleop crashed:', file=sys.stderr)
        traceback.print_exc()
        raise
    finally:
        try:
            node.stop()
        finally:
            os.set_blocking(fd, was_blocking)
            termios.tcsetattr(fd, termios.TCSADRAIN, settings)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
