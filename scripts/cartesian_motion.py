#!/usr/bin/env python3

import math
import os
import sys

from robot_cli import comma_separated, output_parser, positive_float, print_output


DEFAULT_CONTROLLER = "trajectory_controller"


def print_waypoints(points, output_format):
    columns = ("#", "Joints (rad)", "Position (m)", "Orientation (x,y,z,w)")
    rows = []
    for index, (joint_names, positions, pose) in enumerate(points, start=1):
        joints = ", ".join(
            f"{name}={value:.4f}" for name, value in zip(joint_names, positions)
        )
        position = pose.position
        orientation = pose.orientation
        xyz = (position.x, position.y, position.z)
        quaternion = (orientation.x, orientation.y, orientation.z, orientation.w)
        record = {
            "waypoint": index,
            "joints": dict(zip(joint_names, positions)),
            "position": {"x": xyz[0], "y": xyz[1], "z": xyz[2]},
            "orientation": {
                "x": quaternion[0], "y": quaternion[1],
                "z": quaternion[2], "w": quaternion[3],
            },
        }
        if output_format != "pretty":
            print_output(record, output_format)
            continue
        rows.append((
            str(index),
            joints,
            ", ".join(f"{value:.4f}" for value in xyz),
            ", ".join(f"{value:.4f}" for value in quaternion),
        ))

    if output_format == "pretty":
        widths = [
            max(len(column), *(len(row[index]) for row in rows))
            for index, column in enumerate(columns)
        ]
        border = "+-" + "-+-".join("-" * width for width in widths) + "-+"
        print(border)
        print("| " + " | ".join(
            column.ljust(widths[index]) for index, column in enumerate(columns)
        ) + " |")
        print(border)
        for row in rows:
            print("| " + " | ".join(
                value.ljust(widths[index]) for index, value in enumerate(row)
            ) + " |")
        print(border)


def main(argv=None):
    parser = output_parser("Plan and optionally execute a Cartesian motion.")
    parser.add_argument("position", type=comma_separated(3), help="Target x,y,z position in metres")
    parser.add_argument(
        "--rotation", type=comma_separated(4), default=[0.0, 0.0, 0.0, 1.0],
        help="Target quaternion x,y,z,w (default: 0,0,0,1)",
    )
    parser.add_argument("--frame", default="base_link", help="Target pose frame (default: base_link)")
    parser.add_argument("--group", default="arm", help="Planning group (default: arm)")
    parser.add_argument("--link", default="sixth_link", help="End-effector link (default: sixth_link)")
    parser.add_argument("--service", default="/compute_cartesian_path")
    parser.add_argument("--execute-action", default="/execute_trajectory")
    parser.add_argument("--fk-service", default="/compute_fk",
                        help="Forward-kinematics service used to display the path")
    parser.add_argument(
        "--controller", default=DEFAULT_CONTROLLER,
        help=f"MoveIt controller name (default: {DEFAULT_CONTROLLER})",
    )
    parser.add_argument("--max-step", type=positive_float, default=0.01,
                        help="Cartesian interpolation step in metres (default: 0.01)")
    parser.add_argument("--jump-threshold", type=float, default=0.0,
                        help="Joint-space jump threshold (default: 0, disabled)")
    parser.add_argument("--timeout", type=positive_float, default=10.0,
                        help="Service discovery and response timeout in seconds")
    args = parser.parse_args(argv)
    if not math.isfinite(args.jump_threshold) or args.jump_threshold < 0:
        parser.error("--jump-threshold must be a finite, nonnegative number")
    rotation_norm = math.hypot(*args.rotation)
    if not math.isfinite(rotation_norm) or rotation_norm == 0:
        parser.error("--rotation must have a finite, nonzero quaternion norm")

    os.environ["RCUTILS_LOGGING_USE_STDOUT"] = "0"
    import rclpy
    from rclpy.action import ActionClient
    from geometry_msgs.msg import Pose
    from moveit_msgs.action import ExecuteTrajectory
    from moveit_msgs.msg import MoveItErrorCodes
    from moveit_msgs.srv import GetCartesianPath, GetPositionFK

    rclpy.init(args=[])
    node = rclpy.create_node("zebra_cartesian_motion")
    try:
        planner = node.create_client(GetCartesianPath, args.service)
        if not planner.wait_for_service(timeout_sec=args.timeout):
            node.get_logger().error(f"Service unavailable: {args.service}")
            return 1

        request = GetCartesianPath.Request()
        request.header.frame_id = args.frame
        request.start_state.is_diff = True
        request.group_name = args.group
        request.link_name = args.link
        waypoint = Pose()
        waypoint.position.x, waypoint.position.y, waypoint.position.z = args.position
        (waypoint.orientation.x, waypoint.orientation.y,
         waypoint.orientation.z, waypoint.orientation.w) = [
            value / rotation_norm for value in args.rotation
        ]
        request.waypoints = [waypoint]
        request.max_step = args.max_step
        request.jump_threshold = args.jump_threshold
        request.avoid_collisions = True

        plan_future = planner.call_async(request)
        rclpy.spin_until_future_complete(node, plan_future, timeout_sec=args.timeout)
        if not plan_future.done():
            node.get_logger().error(f"Cartesian planning timed out: {args.service}")
            return 1
        plan = plan_future.result()
        if plan is None:
            node.get_logger().error(f"No response from {args.service}")
            return 1
        if plan.error_code.val != MoveItErrorCodes.SUCCESS:
            node.get_logger().error(f"Cartesian planning failed with code {plan.error_code.val}")
            return 1
        if not math.isfinite(plan.fraction) or plan.fraction < 1.0:
            node.get_logger().error(
                f"Cartesian path is incomplete ({plan.fraction:.1%}); refusing to execute it"
            )
            return 1

        joint_trajectory = plan.solution.joint_trajectory
        joint_names = list(joint_trajectory.joint_names)
        trajectory_points = list(joint_trajectory.points)
        if not joint_names or not trajectory_points:
            node.get_logger().error("Cartesian path contains no joint waypoints")
            return 1

        fk_client = node.create_client(GetPositionFK, args.fk_service)
        if not fk_client.wait_for_service(timeout_sec=args.timeout):
            node.get_logger().error(f"Service unavailable: {args.fk_service}")
            return 1
        waypoint_poses = []
        for index, trajectory_point in enumerate(trajectory_points, start=1):
            if len(trajectory_point.positions) != len(joint_names):
                node.get_logger().error(
                    f"Cartesian waypoint {index} has a different number of positions and joints"
                )
                return 1
            fk_request = GetPositionFK.Request()
            fk_request.header.frame_id = args.frame
            fk_request.fk_link_names = [args.link]
            fk_request.robot_state.is_diff = True
            fk_request.robot_state.joint_state.name = joint_names
            fk_request.robot_state.joint_state.position = list(trajectory_point.positions)
            fk_future = fk_client.call_async(fk_request)
            rclpy.spin_until_future_complete(node, fk_future, timeout_sec=args.timeout)
            if not fk_future.done():
                node.get_logger().error(f"FK timed out for Cartesian waypoint {index}")
                return 1
            fk_result = fk_future.result()
            if fk_result is None or fk_result.error_code.val != MoveItErrorCodes.SUCCESS:
                code = None if fk_result is None else fk_result.error_code.val
                node.get_logger().error(f"FK failed for Cartesian waypoint {index}: {code}")
                return 1
            if len(fk_result.pose_stamped) != 1:
                node.get_logger().error(
                    f"FK returned {len(fk_result.pose_stamped)} poses for waypoint {index}"
                )
                return 1
            waypoint_poses.append(
                (joint_names, list(trajectory_point.positions), fk_result.pose_stamped[0].pose)
            )

        print_output({"fraction": plan.fraction}, args.output)
        print_waypoints(waypoint_poses, args.output)
        print("Execute this trajectory? [y/N] ", file=sys.stderr, end="", flush=True)
        try:
            confirmation = input().strip().lower()
        except EOFError:
            confirmation = ""
        if confirmation not in ("y", "yes"):
            print_output({"execution": "cancelled"}, args.output)
            return 0

        executor = ActionClient(node, ExecuteTrajectory, args.execute_action)
        if not executor.wait_for_server(timeout_sec=args.timeout):
            node.get_logger().error(f"Action server unavailable: {args.execute_action}")
            return 1
        execute_request = ExecuteTrajectory.Goal()
        execute_request.trajectory = plan.solution
        execute_request.controller_names = [args.controller]

        goal_future = executor.send_goal_async(execute_request)
        rclpy.spin_until_future_complete(node, goal_future, timeout_sec=args.timeout)
        if not goal_future.done():
            node.get_logger().error(f"Trajectory goal request timed out: {args.execute_action}")
            return 1
        goal_handle = goal_future.result()
        if goal_handle is None:
            node.get_logger().error(f"No response from {args.execute_action}")
            return 1
        if not goal_handle.accepted:
            node.get_logger().error("Trajectory execution goal was rejected")
            return 1

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=args.timeout)
        if not result_future.done():
            node.get_logger().error(f"Trajectory execution timed out: {args.execute_action}")
            return 1
        wrapped_result = result_future.result()
        if wrapped_result is None:
            node.get_logger().error(f"No execution result from {args.execute_action}")
            return 1
        if wrapped_result.result.error_code.val != MoveItErrorCodes.SUCCESS:
            node.get_logger().error(
                f"Trajectory execution failed with code {wrapped_result.result.error_code.val}"
            )
            return 1
        print_output({"execution": "succeeded"}, args.output)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
