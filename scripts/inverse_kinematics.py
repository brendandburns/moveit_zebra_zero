#!/usr/bin/env python3

import math
import os

from robot_cli import compute_ik, comma_separated, kinematics_parser, message_dict, print_output


def main(argv=None):
    parser = kinematics_parser("Compute joint angles from a 3D position and optional quaternion.", "/compute_ik")
    parser.add_argument("position", type=comma_separated(3), help="x,y,z (metres)")
    parser.add_argument("--rotation", type=comma_separated(4), default=[0.0, 0.0, 0.0, 1.0],
                        help="Quaternion x,y,z,w (default: identity; normalized automatically)")
    parser.add_argument("--group", default="arm")
    parser.add_argument("--seed", type=comma_separated(6),
                        help="Optional starting joint angles q1,q2,q3,q4,q5,q6 (radians)")
    args = parser.parse_args(argv)
    norm = math.hypot(*args.rotation)
    if norm == 0 or not math.isfinite(norm):
        parser.error("Rotation must have a finite, nonzero quaternion norm")

    os.environ["RCUTILS_LOGGING_USE_STDOUT"] = "0"
    import rclpy

    rclpy.init(args=[])
    node = rclpy.create_node("zebra_kinematics_client")
    try:
        response = compute_ik(
            node, args.position, [item / norm for item in args.rotation],
            args.frame, args.group, args.link, args.service, args.timeout, args.seed,
        )
        if response is None:
            return 1
        print_output(message_dict(response), args.output)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
