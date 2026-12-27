#!/usr/bin/env python3

import subprocess
import sys

from robot_cli import run_ros2


STATUS_MESSAGES = {
    "0": "No warning",
    "1": "Decelerate approaching singularity",
    "2": "Halt for singularity",
    "3": "Decelerate for leaving singularity",
    "4": "Decelerate for collision",
    "5": "Halt for collision",
    "6": "Joint bound",
}


def main():
    try:
        result = subprocess.run(
            ["ros2", "topic", "echo", "--once", "--field", "code",
             "--no-lost-messages", "/servo_node/status"],
            capture_output=True, text=True, check=False,
        )
    except OSError as error:
        print(f"Unable to run ros2: {error}", file=sys.stderr)
        return 1
    if result.stderr:
        print(result.stderr, file=sys.stderr, end="")
    if result.returncode:
        return result.returncode
    lines = result.stdout.splitlines()
    if not lines:
        print("No servo status received", file=sys.stderr)
        return 1
    code = lines[0].strip()
    print(STATUS_MESSAGES.get(code, f"Unknown code: {code}"), flush=True)
    return run_ros2("topic", "echo", "--once", "/servo/pause_servo")


if __name__ == "__main__":
    raise SystemExit(main())
