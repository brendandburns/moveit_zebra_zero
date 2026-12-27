#!/usr/bin/env python3

import sys

from robot_cli import publish


if __name__ == "__main__":
    raise SystemExit(publish(
        "/servo_node/delta_twist_cmds", "geometry_msgs/TwistStamped",
        {"header": {"stamp": "now", "frame_id": "sixth_link"},
         "twist": {"linear": {"x": 0.0, "y": 0.0, "z": 0.5},
                   "angular": {"x": 0.0, "y": 0.0, "z": 0.0}}},
        options=sys.argv[1:],
    ))
