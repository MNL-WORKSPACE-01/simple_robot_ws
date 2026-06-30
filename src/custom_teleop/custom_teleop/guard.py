#!/usr/bin/env python3
import subprocess
import sys
import time


def main() -> None:
    print('wasd_teleop_guard: starting. Press q in teleop to exit normally.')
    while True:
        proc = subprocess.run(
            [sys.executable, '-m', 'custom_teleop.teleop'],
            stdin=sys.stdin,
            stdout=sys.stdout,
            stderr=sys.stderr,
        )
        if proc.returncode == 0:
            print('\nwasd_teleop_guard: teleop exited normally.')
            return
        print(
            f'\nwasd_teleop_guard: teleop exited with code {proc.returncode}; '
            'restarting in 1s...'
        )
        time.sleep(1.0)


if __name__ == '__main__':
    main()
