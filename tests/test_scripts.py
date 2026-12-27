import contextlib
import io
import json
from pathlib import Path
import runpy
import sys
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
        service, request, name, timeout = call.call_args.args
        self.assertIs(service, self.fk_type)
        self.assertEqual(name, "/fk")
        self.assertEqual(timeout, 2.0)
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
        service, request, name, timeout = call.call_args.args
        self.assertIs(service, self.ik_type)
        self.assertEqual((name, timeout), ("/compute_ik", 10.0))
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
        ]
        for module, args in cases:
            with self.subTest(args=args), patch.object(module, "call_kinematics") as call:
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                    module.main(args)
                self.assertEqual(error.exception.code, 2)
                call.assert_not_called()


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
                }), contextlib.redirect_stdout(io.StringIO()) as output:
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


class ServoTests(unittest.TestCase):
    def test_activation_types_and_failure_exit_codes(self):
        for script, command in (("activate_joint_jog", 0), ("activate_twist", 1), ("activate_pose", 2)):
            with self.subTest(script=script), patch.object(
                robot_cli.subprocess, "run", return_value=SimpleNamespace(returncode=7),
            ) as run:
                with self.assertRaises(SystemExit) as error:
                    runpy.run_module(script, run_name="__main__")
                self.assertEqual(error.exception.code, 7)
                args = run.call_args.args[0]
                self.assertEqual(args[:5], [
                    "ros2", "service", "call", "/servo_node/switch_command_type",
                    "moveit_msgs/srv/ServoCommandType",
                ])
                self.assertEqual(json.loads(args[5]), {"command_type": command})

    def test_servo_publish_payloads(self):
        for script, topic in (
            ("jog_joint", "/servo_node/delta_joint_cmds"),
            ("servo_pose", "/servo_node/pose_target_cmds"),
            ("servo_twist", "/servo_node/delta_twist_cmds"),
        ):
            with self.subTest(script=script), patch.object(
                robot_cli.subprocess, "run", return_value=SimpleNamespace(returncode=0),
            ) as run, patch.object(sys, "argv", [script, "--once", "--rate", "5"]):
                with self.assertRaises(SystemExit) as error:
                    runpy.run_module(script, run_name="__main__")
                self.assertEqual(error.exception.code, 0)
                args = run.call_args.args[0]
                self.assertIn(topic, args)
                payload = json.loads(args[-1])
                self.assertEqual(payload["header"]["stamp"], "now")
                if script == "jog_joint":
                    self.assertEqual(payload["joint_names"], ["first_joint"])
                    self.assertEqual(payload["velocities"], [-1])
                elif script == "servo_pose":
                    self.assertEqual(payload["pose"]["position"]["z"], 0.7)
                    self.assertEqual(payload["pose"]["orientation"]["w"], 1.0)
                else:
                    self.assertEqual(args[3:6], ["--once", "--rate", "5"])
                    self.assertEqual(payload["header"]["frame_id"], "sixth_link")
                    self.assertEqual(payload["twist"]["linear"]["z"], 0.5)

    def test_status_and_pause(self):
        for code, expected in (("5", "Halt for collision"), ("99", "Unknown code: 99")):
            with self.subTest(code=code), patch.object(
                servo_status.subprocess, "run",
                return_value=SimpleNamespace(returncode=0, stdout=f"{code}\n---\n", stderr=""),
            ), patch.object(servo_status, "run_ros2", return_value=0) as pause:
                with contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(servo_status.main(), 0)
                self.assertEqual(output.getvalue().strip(), expected)
                pause.assert_called_once_with("topic", "echo", "--once", "/servo/pause_servo")

    def test_twist_continuous_publishing_by_default(self):
        with patch.object(robot_cli.subprocess, "run",
                          return_value=SimpleNamespace(returncode=0)) as run:
            with patch.object(sys, "argv", ["servo_twist.py"]), self.assertRaises(SystemExit):
                runpy.run_module("servo_twist", run_name="__main__")
        self.assertEqual(run.call_args.args[0][3], "/servo_node/delta_twist_cmds")

    def test_status_errors_do_not_read_pause(self):
        for returncode, stdout in ((3, ""), (0, "")):
            with self.subTest(returncode=returncode), patch.object(
                servo_status.subprocess, "run",
                return_value=SimpleNamespace(returncode=returncode, stdout=stdout, stderr=""),
            ), patch.object(servo_status, "run_ros2") as pause:
                with contextlib.redirect_stderr(io.StringIO()):
                    self.assertNotEqual(servo_status.main(), 0)
                pause.assert_not_called()

    def test_missing_ros2_is_reported(self):
        with patch.object(robot_cli.subprocess, "run", side_effect=FileNotFoundError("ros2")):
            with contextlib.redirect_stderr(io.StringIO()) as output:
                self.assertEqual(robot_cli.activate(0), 1)
            self.assertIn("Unable to run ros2", output.getvalue())


if __name__ == "__main__":
    unittest.main()
