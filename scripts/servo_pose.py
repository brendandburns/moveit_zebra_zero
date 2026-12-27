#!/usr/bin/env python3

from robot_cli import publish


if __name__ == "__main__":
    raise SystemExit(publish(
        "/servo_node/pose_target_cmds", "geometry_msgs/PoseStamped",
        {"header": {"stamp": "now", "frame_id": "world"},
         "pose": {"position": {"x": 0.0, "y": 0.0, "z": 0.7},
                  "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}},
    ))
