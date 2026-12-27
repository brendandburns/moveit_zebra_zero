#!/usr/bin/env python3

import math

from robot_cli import JOINT_NAMES, call_kinematics, comma_separated, kinematics_parser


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

    from moveit_msgs.srv import GetPositionIK

    request = GetPositionIK.Request()
    ik = request.ik_request
    ik.group_name = args.group
    ik.ik_link_name = args.link
    ik.pose_stamped.header.frame_id = args.frame
    position = ik.pose_stamped.pose.position
    position.x, position.y, position.z = args.position
    rotation = ik.pose_stamped.pose.orientation
    rotation.x, rotation.y, rotation.z, rotation.w = [item / norm for item in args.rotation]
    ik.avoid_collisions = True
    ik.timeout.sec = int(args.timeout)
    ik.timeout.nanosec = int((args.timeout - ik.timeout.sec) * 1_000_000_000)
    ik.robot_state.is_diff = True
    if args.seed is not None:
        ik.robot_state.joint_state.name = JOINT_NAMES.copy()
        ik.robot_state.joint_state.position = args.seed
    return call_kinematics(GetPositionIK, request, args.service, args.timeout, args.output)


if __name__ == "__main__":
    raise SystemExit(main())
