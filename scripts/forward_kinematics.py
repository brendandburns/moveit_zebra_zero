#!/usr/bin/env python3

from robot_cli import JOINT_NAMES, call_kinematics, comma_separated, kinematics_parser


def main(argv=None):
    parser = kinematics_parser("Compute a link pose from six joint angles in radians.", "/compute_fk")
    parser.add_argument("joints", type=comma_separated(6), help="q1,q2,q3,q4,q5,q6 (radians)")
    args = parser.parse_args(argv)

    from moveit_msgs.srv import GetPositionFK

    request = GetPositionFK.Request()
    request.header.frame_id = args.frame
    request.fk_link_names = [args.link]
    request.robot_state.joint_state.name = JOINT_NAMES.copy()
    request.robot_state.joint_state.position = args.joints
    return call_kinematics(GetPositionFK, request, args.service, args.timeout, args.output)


if __name__ == "__main__":
    raise SystemExit(main())
