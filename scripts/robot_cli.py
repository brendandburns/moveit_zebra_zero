"""Shared command-line helpers for the Zebra Zero scripts."""

import argparse
import json
import math
import os
import pprint
import subprocess
import sys


JOINT_NAMES = [
    "first_joint", "second_joint", "third_joint",
    "fourth_joint", "fifth_joint", "sixth_joint",
]


def add_output_option(parser):
    parser.add_argument(
        "--output", choices=("pretty", "json", "oneline"), default="pretty",
        help="Output format (default: pretty)",
    )
    return parser


def output_parser(description):
    return add_output_option(argparse.ArgumentParser(description=description))


def print_output(data, output_format="pretty"):
    if output_format == "json":
        text = json.dumps(data, ensure_ascii=True, allow_nan=False)
    elif output_format == "oneline":
        text = " ".join(
            f"{key}={json.dumps(value, ensure_ascii=True, allow_nan=False, separators=(',', ':'))}"
            for key, value in data.items()
        )
    else:
        text = pprint.pformat(data, sort_dicts=False)
    print(text, flush=True)


def message_dict(message):
    from rosidl_runtime_py.convert import message_to_ordereddict

    def plain(value):
        if isinstance(value, dict):
            return {key: plain(item) for key, item in value.items()}
        if isinstance(value, (tuple, list)):
            return [plain(item) for item in value]
        return value

    return plain(message_to_ordereddict(message))


def ros_environment():
    return {**os.environ, "PYTHONUNBUFFERED": "1", "RCUTILS_LOGGING_USE_STDOUT": "0"}


def run_ros2(*arguments, output_format="pretty"):
    try:
        with subprocess.Popen(
            ["ros2", *arguments], stdout=subprocess.PIPE, text=True, bufsize=1,
            env=ros_environment(),
        ) as process:
            for line in process.stdout:
                print_output({"output": line.rstrip("\n")}, output_format)
            return process.wait()
    except OSError as error:
        print(f"Unable to run ros2: {error}", file=sys.stderr)
        return 1


def activate(command_type, argv=None):
    args = output_parser("Switch the Servo command type.").parse_args(argv)
    return run_ros2(
        "service", "call", "/servo_node/switch_command_type",
        "moveit_msgs/srv/ServoCommandType",
        json.dumps({"command_type": command_type}),
        output_format=args.output,
    )


def publish(topic, message_type, message, continuous=False, argv=None):
    parser = output_parser("Publish an example Servo command.")
    if continuous:
        args, options = parser.parse_known_args(argv)
    else:
        args = parser.parse_args(argv)
        options = ["--once"]
    return run_ros2(
        "topic", "pub", *options, topic, message_type, json.dumps(message),
        output_format=args.output,
    )


def comma_separated(count):
    def parse(value):
        try:
            numbers = [float(item) for item in value.split(",")]
        except ValueError as error:
            raise argparse.ArgumentTypeError("Expected comma-separated numbers") from error
        if len(numbers) != count or not all(math.isfinite(item) for item in numbers):
            raise argparse.ArgumentTypeError(f"Expected exactly {count} finite numbers")
        return numbers
    return parse


def positive_float(value):
    try:
        number = float(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError("Expected a positive finite number") from error
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("Expected a positive finite number")
    return number


def kinematics_parser(description, service):
    parser = output_parser(description)
    parser.add_argument("--service", default=service)
    parser.add_argument("--frame", default="world", help="Reference frame (default: world)")
    parser.add_argument("--link", default="sixth_link", help="Target link (default: sixth_link)")
    parser.add_argument("--timeout", type=positive_float, default=10.0,
                        help="Service discovery and response timeout in seconds")
    return parser


def compute_ik(node, position, rotation, frame, group, link, service_name, timeout, seed=None):
    import rclpy
    from moveit_msgs.msg import MoveItErrorCodes
    from moveit_msgs.srv import GetPositionIK

    request = GetPositionIK.Request()
    ik = request.ik_request
    ik.group_name = group
    ik.ik_link_name = link
    ik.pose_stamped.header.frame_id = frame
    pose = ik.pose_stamped.pose
    pose.position.x, pose.position.y, pose.position.z = position
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = rotation
    ik.avoid_collisions = True
    ik.timeout.sec = int(timeout)
    ik.timeout.nanosec = int((timeout - ik.timeout.sec) * 1_000_000_000)
    ik.robot_state.is_diff = True
    if seed is not None:
        ik.robot_state.joint_state.name = JOINT_NAMES.copy()
        ik.robot_state.joint_state.position = seed

    client = node.create_client(GetPositionIK, service_name)
    if not client.wait_for_service(timeout_sec=timeout):
        node.get_logger().error(f"Service unavailable: {service_name}")
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        node.get_logger().error(f"IK request timed out: {service_name}")
        return None
    response = future.result()
    if response is None:
        node.get_logger().error(f"No response from {service_name}")
        return None
    if response.error_code.val != MoveItErrorCodes.SUCCESS:
        node.get_logger().error(f"IK failed with code {response.error_code.val}")
        return None
    return response


def call_kinematics(service_type, request, service_name, timeout, output_format="pretty"):
    os.environ["RCUTILS_LOGGING_USE_STDOUT"] = "0"
    import rclpy
    from moveit_msgs.msg import MoveItErrorCodes

    rclpy.init(args=[])
    node = rclpy.create_node("zebra_kinematics_client")
    try:
        client = node.create_client(service_type, service_name)
        if not client.wait_for_service(timeout_sec=timeout):
            node.get_logger().error(f"Service unavailable: {service_name}")
            return 1
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            node.get_logger().error(f"Service request timed out: {service_name}")
            return 1
        response = future.result()
        if response is None:
            node.get_logger().error(f"No response from {service_name}")
            return 1
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            node.get_logger().error(f"MoveIt error code: {response.error_code.val}")
            return 1
        print_output(message_dict(response), output_format)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()
