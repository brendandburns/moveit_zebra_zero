"""Shared command-line helpers for the Zebra Zero scripts."""

import argparse
import json
import math
import subprocess
import sys


JOINT_NAMES = [
    "first_joint", "second_joint", "third_joint",
    "fourth_joint", "fifth_joint", "sixth_joint",
]


def run_ros2(*arguments):
    try:
        return subprocess.run(["ros2", *arguments], check=False).returncode
    except OSError as error:
        print(f"Unable to run ros2: {error}", file=sys.stderr)
        return 1


def activate(command_type):
    return run_ros2(
        "service", "call", "/servo_node/switch_command_type",
        "moveit_msgs/srv/ServoCommandType",
        json.dumps({"command_type": command_type}),
    )


def publish(topic, message_type, message, options=("--once",)):
    return run_ros2("topic", "pub", *options, topic, message_type, json.dumps(message))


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
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--service", default=service)
    parser.add_argument("--frame", default="world", help="Reference frame (default: world)")
    parser.add_argument("--link", default="sixth_link", help="Target link (default: sixth_link)")
    parser.add_argument("--timeout", type=positive_float, default=10.0,
                        help="Service discovery and response timeout in seconds")
    return parser


def call_kinematics(service_type, request, service_name, timeout):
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
        print(response)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()
