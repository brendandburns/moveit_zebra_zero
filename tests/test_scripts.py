import contextlib
from collections import OrderedDict
import io
import json
import os
from pathlib import Path
import runpy
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import forward_kinematics
import inverse_kinematics
import robot_cli
import servo_status


def robot_state():
    return SimpleNamespace(
        joint_state=SimpleNamespace(name=[], position=[]), is_diff=False,
    )


def fk_request():
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=""), fk_link_names=[], robot_state=robot_state(),
    )


def ik_request():
    return SimpleNamespace(ik_request=SimpleNamespace(
        group_name="", ik_link_name="", avoid_collisions=False,
        robot_state=robot_state(), timeout=SimpleNamespace(sec=0, nanosec=0),
        pose_stamped=SimpleNamespace(
            header=SimpleNamespace(frame_id=""),
            pose=SimpleNamespace(position=SimpleNamespace(), orientation=SimpleNamespace()),
        ),
    ))


class KinematicsTests(unittest.TestCase):
    def setUp(self):
        self.fk_type = SimpleNamespace(Request=fk_request)
        self.ik_type = SimpleNamespace(Request=ik_request)
        self.modules = patch.dict(sys.modules, {
            "moveit_msgs": SimpleNamespace(),
            "moveit_msgs.srv": SimpleNamespace(
                GetPositionFK=self.fk_type, GetPositionIK=self.ik_type,
            ),
        })
        self.modules.start()
        self.addCleanup(self.modules.stop)

    def test_fk_joint_order_and_overrides(self):
        with patch.object(forward_kinematics, "call_kinematics", return_value=0) as call:
            self.assertEqual(forward_kinematics.main([
                "--service", "/fk", "--frame", "base_link", "--link", "fifth_link",
                "--timeout", "2", "--", "-1,2,3,4,5,6",
            ]), 0)
        service, request, name, timeout, output = call.call_args.args
        self.assertIs(service, self.fk_type)
        self.assertEqual(name, "/fk")
        self.assertEqual(timeout, 2.0)
        self.assertEqual(output, "pretty")
        self.assertEqual(request.header.frame_id, "base_link")
        self.assertEqual(request.fk_link_names, ["fifth_link"])
        self.assertEqual(request.robot_state.joint_state.name, [
            "first_joint", "second_joint", "third_joint",
            "fourth_joint", "fifth_joint", "sixth_joint",
        ])
        self.assertEqual(request.robot_state.joint_state.position, [-1, 2, 3, 4, 5, 6])

    def test_ik_identity_and_current_state(self):
        with patch.object(inverse_kinematics, "call_kinematics", return_value=0) as call:
            self.assertEqual(inverse_kinematics.main(["0.45,0,0.2"]), 0)
        service, request, name, timeout, output = call.call_args.args
        self.assertIs(service, self.ik_type)
        self.assertEqual((name, timeout), ("/compute_ik", 10.0))
        self.assertEqual(output, "pretty")
        ik = request.ik_request
        self.assertEqual((ik.group_name, ik.ik_link_name), ("arm", "sixth_link"))
        self.assertEqual(ik.pose_stamped.header.frame_id, "world")
        self.assertEqual(vars(ik.pose_stamped.pose.position), {"x": 0.45, "y": 0.0, "z": 0.2})
        self.assertEqual(vars(ik.pose_stamped.pose.orientation),
                         {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0})
        self.assertTrue(ik.robot_state.is_diff)
        self.assertEqual(ik.robot_state.joint_state.name, [])
        self.assertTrue(ik.avoid_collisions)

    def test_ik_rotation_seed_and_timeout(self):
        with patch.object(inverse_kinematics, "call_kinematics", return_value=0) as call:
            inverse_kinematics.main([
                "1,2,3", "--rotation", "0,2,0,2", "--seed", "1,2,3,4,5,6",
                "--timeout", "2.5", "--group", "custom",
            ])
        ik = call.call_args.args[1].ik_request
        self.assertEqual(ik.group_name, "custom")
        self.assertAlmostEqual(ik.pose_stamped.pose.orientation.y, 2 ** -0.5)
        self.assertAlmostEqual(ik.pose_stamped.pose.orientation.w, 2 ** -0.5)
        self.assertEqual(ik.robot_state.joint_state.position, [1, 2, 3, 4, 5, 6])
        self.assertEqual(len(ik.robot_state.joint_state.name), 6)
        self.assertEqual((ik.timeout.sec, ik.timeout.nanosec), (2, 500_000_000))

    def test_invalid_inputs_never_call_service(self):
        cases = [
            (forward_kinematics, ["1,2"]),
            (forward_kinematics, ["0,0,0,0,0,nan"]),
            (inverse_kinematics, ["1,2,inf"]),
            (inverse_kinematics, ["a,b,c"]),
            (inverse_kinematics, ["1,2,3", "--rotation", "0,0,0,0"]),
            (inverse_kinematics, ["1,2,3", "--rotation", "1,2,3"]),
            (inverse_kinematics, ["1,2,3", "--timeout", "0"]),
            (inverse_kinematics, ["1,2,3", "--timeout", "nan"]),
            (inverse_kinematics, ["1,2,3", "--output", "invalid"]),
        ]
        for module, args in cases:
            with self.subTest(args=args), patch.object(module, "call_kinematics") as call:
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                    module.main(args)
                self.assertEqual(error.exception.code, 2)
                call.assert_not_called()

    def test_kinematics_output_option_is_forwarded(self):
        for module, values in ((forward_kinematics, "0,0,0,0,0,0"),
                               (inverse_kinematics, "1,2,3")):
            for output_format in ("json", "oneline", "pretty"):
                with self.subTest(module=module.__name__, output_format=output_format):
                    with patch.object(module, "call_kinematics", return_value=0) as call:
                        module.main([values, "--output", output_format])
                    self.assertEqual(call.call_args.args[-1], output_format)


class ServiceTests(unittest.TestCase):
    def test_service_success_and_failures_cleanup(self):
        for scenario in ("success", "unavailable", "timeout", "moveit_error", "no_response", "exception"):
            with self.subTest(scenario=scenario):
                node = Mock()
                client = node.create_client.return_value
                client.wait_for_service.return_value = scenario != "unavailable"
                future = client.call_async.return_value
                future.done.return_value = scenario != "timeout"
                future.result.return_value = (
                    None if scenario == "no_response" else SimpleNamespace(
                        error_code=SimpleNamespace(val=-31 if scenario == "moveit_error" else 1),
                    )
                )
                if scenario == "exception":
                    future.result.side_effect = RuntimeError("transport failure")
                ros = Mock()
                ros.create_node.return_value = node
                with patch.dict(sys.modules, {
                    "rclpy": ros,
                    "moveit_msgs.msg": SimpleNamespace(MoveItErrorCodes=SimpleNamespace(SUCCESS=1)),
                }), patch.object(robot_cli, "message_dict", return_value={"error_code": {"val": 1}}), \
                        contextlib.redirect_stdout(io.StringIO()) as output:
                    if scenario == "exception":
                        with self.assertRaisesRegex(RuntimeError, "transport failure"):
                            robot_cli.call_kinematics(object(), object(), "/compute_fk", 2.0)
                    else:
                        result = robot_cli.call_kinematics(object(), object(), "/compute_fk", 2.0)
                        self.assertEqual(result, 0 if scenario == "success" else 1)
                        self.assertEqual(bool(output.getvalue()), scenario == "success")
                node.destroy_node.assert_called_once()
                ros.shutdown.assert_called_once()
                if scenario not in ("success", "exception"):
                    node.get_logger.return_value.error.assert_called_once()

    def test_service_response_format(self):
        response = {"pose_stamped": [{"pose": {"position": {"x": 0.45}}}]}
        ros = Mock()
        future = ros.create_node.return_value.create_client.return_value.call_async.return_value
        future.done.return_value = True
        future.result.return_value = SimpleNamespace(error_code=SimpleNamespace(val=1))
        with patch.dict(sys.modules, {
            "rclpy": ros,
            "moveit_msgs.msg": SimpleNamespace(MoveItErrorCodes=SimpleNamespace(SUCCESS=1)),
        }), patch.object(robot_cli, "message_dict", return_value=response):
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(robot_cli.call_kinematics(object(), object(), "/fk", 1, "json"), 0)
            self.assertEqual(json.loads(out.getvalue()), response)
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(robot_cli.call_kinematics(object(), object(), "/fk", 1, "oneline"), 0)
            self.assertEqual(out.getvalue().strip(),
                             'pose_stamped=[{"pose":{"position":{"x":0.45}}}]')


class ServoTests(unittest.TestCase):
    def test_activation_types_and_failure_exit_codes(self):
        for script, command in (("activate_joint_jog", 0), ("activate_twist", 1), ("activate_pose", 2)):
            with self.subTest(script=script), patch.object(
                robot_cli, "run_ros2", return_value=7,
            ) as run, patch.object(sys, "argv", [script, "--output", "json"]):
                with self.assertRaises(SystemExit) as error:
                    runpy.run_module(script, run_name="__main__")
                self.assertEqual(error.exception.code, 7)
                args = run.call_args.args
                self.assertEqual(args[:4], (
                    "service", "call", "/servo_node/switch_command_type",
                    "moveit_msgs/srv/ServoCommandType",
                ))
                self.assertEqual(json.loads(args[4]), {"command_type": command})
                self.assertEqual(run.call_args.kwargs["output_format"], "json")

    def test_servo_publish_payloads(self):
        for script, topic in (
            ("jog_joint", "/servo_node/delta_joint_cmds"),
            ("servo_pose", "/servo_node/pose_target_cmds"),
            ("servo_twist", "/servo_node/delta_twist_cmds"),
        ):
            with self.subTest(script=script), patch.object(
                robot_cli, "run_ros2", return_value=0,
            ) as run, patch.object(
                sys, "argv", [script, "--output", "oneline"] +
                (["--once", "--rate", "5"] if script == "servo_twist" else []),
            ):
                with self.assertRaises(SystemExit) as error:
                    runpy.run_module(script, run_name="__main__")
                self.assertEqual(error.exception.code, 0)
                args = run.call_args.args
                self.assertIn(topic, args)
                self.assertEqual(run.call_args.kwargs["output_format"], "oneline")
                payload = json.loads(args[-1])
                self.assertEqual(payload["header"]["stamp"], "now")
                if script == "jog_joint":
                    self.assertEqual(payload["joint_names"], ["first_joint"])
                    self.assertEqual(payload["velocities"], [-1])
                elif script == "servo_pose":
                    self.assertEqual(payload["pose"]["position"]["z"], 0.7)
                    self.assertEqual(payload["pose"]["orientation"]["w"], 1.0)
                else:
                    self.assertEqual(args[2:5], ("--once", "--rate", "5"))
                    self.assertEqual(payload["header"]["frame_id"], "sixth_link")
                    self.assertEqual(payload["twist"]["linear"]["z"], 0.5)

    def test_status_and_pause(self):
        for code, expected in (("5", "Halt for collision"), ("99", "Unknown code: 99")):
            with self.subTest(code=code), patch.object(
                servo_status.subprocess, "run",
                return_value=SimpleNamespace(returncode=0, stdout=f"{code}\n---\n", stderr=""),
            ), patch.object(servo_status, "run_ros2", return_value=0) as pause:
                with contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(servo_status.main([]), 0)
                self.assertEqual(
                    output.getvalue().strip(), repr({"code": code, "description": expected}),
                )
                pause.assert_called_once_with(
                    "topic", "echo", "--once", "/servo/pause_servo", output_format="pretty",
                )

    def test_twist_continuous_publishing_by_default(self):
        with patch.object(robot_cli, "run_ros2", return_value=0) as run:
            with patch.object(sys, "argv", ["servo_twist.py"]), self.assertRaises(SystemExit):
                runpy.run_module("servo_twist", run_name="__main__")
        self.assertEqual(run.call_args.args[2], "/servo_node/delta_twist_cmds")

    def test_status_errors_do_not_read_pause(self):
        for returncode, stdout in ((3, ""), (0, "")):
            with self.subTest(returncode=returncode), patch.object(
                servo_status.subprocess, "run",
                return_value=SimpleNamespace(returncode=returncode, stdout=stdout, stderr=""),
            ), patch.object(servo_status, "run_ros2") as pause:
                with contextlib.redirect_stderr(io.StringIO()):
                    self.assertNotEqual(servo_status.main([]), 0)
                pause.assert_not_called()

    def test_missing_ros2_is_reported(self):
        with patch.object(robot_cli.subprocess, "Popen", side_effect=FileNotFoundError("ros2")):
            with contextlib.redirect_stderr(io.StringIO()) as output:
                self.assertEqual(robot_cli.activate(0, []), 1)
            self.assertIn("Unable to run ros2", output.getvalue())


class OutputTests(unittest.TestCase):
    def test_formats_preserve_nested_values_and_escape_newlines(self):
        data = {"pose": {"x": 1.5, "names": ["one", "two"]}, "message": "a\nb"}
        outputs = {}
        for output_format in ("pretty", "json", "oneline"):
            with self.subTest(output_format=output_format), contextlib.redirect_stdout(io.StringIO()) as out:
                robot_cli.print_output(data, output_format)
                outputs[output_format] = out.getvalue()
        self.assertEqual(json.loads(outputs["json"]), data)
        self.assertEqual(len(outputs["json"].splitlines()), 1)
        self.assertEqual(len(outputs["oneline"].splitlines()), 1)
        self.assertIn('pose={"x":1.5,"names":["one","two"]}', outputs["oneline"])
        self.assertIn("'pose':", outputs["pretty"])
        self.assertIn("'names':", outputs["pretty"])

    def test_ros_message_dict_converts_nested_ordered_mappings(self):
        converter = Mock(return_value=OrderedDict([
            ("poses", [OrderedDict([("position", OrderedDict([("x", 1.5)]))])]),
        ]))
        with patch.dict(sys.modules, {
            "rosidl_runtime_py": SimpleNamespace(),
            "rosidl_runtime_py.convert": SimpleNamespace(message_to_ordereddict=converter),
        }):
            self.assertEqual(robot_cli.message_dict(object()), {"poses": [{"position": {"x": 1.5}}]})
            self.assertIs(type(robot_cli.message_dict(object())["poses"][0]), dict)

    def test_ros2_output_stream_and_failure_code(self):
        with tempfile.TemporaryDirectory() as directory:
            executable = Path(directory) / "ros2"
            executable.write_text("#!/usr/bin/env python3\nprint('first')\nprint('second')\nexit(7)\n")
            executable.chmod(0o755)
            path = directory + os.pathsep + os.environ.get("PATH", "")
            with patch.dict(os.environ, {"PATH": path}), contextlib.redirect_stdout(io.StringIO()) as out:
                result = robot_cli.run_ros2("topic", "pub", output_format="json")
        self.assertEqual(result, 7)
        self.assertEqual([json.loads(line) for line in out.getvalue().splitlines()],
                         [{"output": "first"}, {"output": "second"}])

    def test_status_json_and_output_forwarding(self):
        with patch.object(
            servo_status.subprocess, "run",
            return_value=SimpleNamespace(returncode=0, stdout="1\n---\n", stderr=""),
        ), patch.object(servo_status, "run_ros2", return_value=0) as pause:
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(servo_status.main(["--output", "json"]), 0)
        self.assertEqual(json.loads(out.getvalue()),
                         {"code": "1", "description": "Decelerate approaching singularity"})
        self.assertEqual(pause.call_args.kwargs["output_format"], "json")

    def test_moveit_example_output_format_and_ros_args(self):
        node = Mock()
        arm = node.get_planning_component.return_value
        arm.plan.return_value = SimpleNamespace(trajectory="trajectory")
        ros = Mock()
        logger = Mock()
        ros_logging = SimpleNamespace(get_logger=Mock(return_value=logger))
        pose = lambda: SimpleNamespace(
            header=SimpleNamespace(),
            pose=SimpleNamespace(orientation=SimpleNamespace(), position=SimpleNamespace()),
        )
        moveit_planning = SimpleNamespace(PlanRequestParameters=Mock(return_value=SimpleNamespace()))
        modules = {
            "rclpy": ros, "rclpy.logging": ros_logging,
            "moveit": SimpleNamespace(MoveItPy=Mock(return_value=node), planning=moveit_planning),
            "moveit.planning": moveit_planning,
            "geometry_msgs": SimpleNamespace(),
            "geometry_msgs.msg": SimpleNamespace(PoseStamped=pose),
        }
        with patch.dict(sys.modules, modules), patch.object(
            robot_cli, "message_dict", return_value={"position": {"x": 1.0}},
        ), patch("time.sleep"), contextlib.redirect_stdout(io.StringIO()) as out:
            module = runpy.run_module("client")
            module["main"](["--output", "json", "--ros-args", "-r", "__node:=example"])
        events = [json.loads(line) for line in out.getvalue().splitlines()]
        self.assertEqual([event["event"] for event in events], [
            "moveit_instance_created", "start_pose", "planning_trajectory", "executing_plan",
        ])
        self.assertEqual(events[1]["pose"], {"position": {"x": 1.0}})
        ros.init.assert_called_once_with(args=["--ros-args", "-r", "__node:=example"])
        node.execute.assert_called_once_with("trajectory", controllers=[])


if __name__ == "__main__":
    unittest.main()
