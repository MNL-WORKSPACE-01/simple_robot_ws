#!/usr/bin/env python3
"""
WASD 텔레옵 — 동시 입력 지원 (curses 기반)
  w/s : 전진/후진
  a/d : 좌/우 조향
  w+a, w+d 등 동시 입력 가능
  z/x : 선속도 감소/증가
  c/v : 각속도 감소/증가
  space : 즉시 정지
  q : 종료
"""
import curses
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

LINEAR_DEFAULT  = 0.25
ANGULAR_DEFAULT = 1.5
LINEAR_STEP     = 0.05
ANGULAR_STEP    = 0.2
LINEAR_MAX      = 0.40
ANGULAR_MAX     = 3.14   # 서보 180° 대응
LOOP_HZ         = 20     # 퍼블리시 주기


def run(stdscr, pub):
    curses.cbreak()
    stdscr.keypad(True)
    stdscr.nodelay(True)   # 논블로킹 — 키 없으면 ERR 반환

    lin = LINEAR_DEFAULT
    ang = ANGULAR_DEFAULT

    def draw(lx, az):
        stdscr.clear()
        stdscr.addstr(0, 0, "WASD 텔레옵  (q: 종료)")
        stdscr.addstr(1, 0, f"선속도 설정: {lin:+.2f} m/s   (z감소 / x증가)")
        stdscr.addstr(2, 0, f"각속도 설정: {ang:+.2f} rad/s (c감소 / v증가)")
        stdscr.addstr(3, 0, "─" * 38)
        stdscr.addstr(4, 0, f"전송 → linear.x: {lx:+.2f}   angular.z: {az:+.2f}")
        stdscr.refresh()

    twist = Twist()
    draw(0.0, 0.0)

    while True:
        keys = set()
        # 큐에 쌓인 키 전부 수집
        while True:
            k = stdscr.getch()
            if k == curses.ERR:
                break
            keys.add(k)

        lx = az = 0.0

        if ord('q') in keys:
            break

        if ord('w') in keys:
            lx += lin
        if ord('s') in keys:
            lx -= lin
        if ord('a') in keys:
            az += ang
        if ord('d') in keys:
            az -= ang
        if ord(' ') in keys:
            lx, az = 0.0, 0.0

        # 속도 조절 (이동 중에도 가능)
        if ord('z') in keys:
            lin = max(0.05, round(lin - LINEAR_STEP, 2))
        if ord('x') in keys:
            lin = min(LINEAR_MAX, round(lin + LINEAR_STEP, 2))
        if ord('c') in keys:
            ang = max(0.2, round(ang - ANGULAR_STEP, 2))
        if ord('v') in keys:
            ang = min(ANGULAR_MAX, round(ang + ANGULAR_STEP, 2))

        twist.linear.x  = lx
        twist.angular.z = az
        pub.publish(twist)
        draw(lx, az)

        time.sleep(1.0 / LOOP_HZ)

    # 정지 후 종료
    pub.publish(Twist())


def main():
    rclpy.init()
    node = Node('teleop_wasd')
    pub  = node.create_publisher(Twist, '/cmd_vel', 10)
    try:
        curses.wrapper(run, pub)
    finally:
        pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
