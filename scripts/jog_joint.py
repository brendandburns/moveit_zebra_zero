#!/usr/bin/env python3

from robot_cli import publish


if __name__ == "__main__":
    raise SystemExit(publish(
        "/servo_node/delta_joint_cmds", "control_msgs/JointJog",
        {"header": {"stamp": "now"}, "joint_names": ["first_joint"], "velocities": [-1]},
    ))
