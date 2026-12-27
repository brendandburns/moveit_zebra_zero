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
import cartesian_motion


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
        self.ik_response = SimpleNamespace(error_code=SimpleNamespace(val=1))
        self.client = Mock()
        self.client.wait_for_service.return_value = True
        self.client.call_async.return_value = Mock(
            done=Mock(return_value=True), result=Mock(return_value=self.ik_response),
        )
        self.node = Mock()
        self.node.create_client.return_value = self.client
        self.ros = Mock()
        self.ros.create_node.return_value = self.node
        self.modules = patch.dict(sys.modules, {
            "rclpy": self.ros,
            "moveit_msgs": SimpleNamespace(),
            "moveit_msgs.msg": SimpleNamespace(MoveItErrorCodes=SimpleNamespace(SUCCESS=1)),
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
        with patch.object(inverse_kinematics, "message_dict", return_value={}), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(inverse_kinematics.main(["0.45,0,0.2"]), 0)
        self.node.create_client.assert_called_once_with(self.ik_type, "/compute_ik")
        self.client.wait_for_service.assert_called_once_with(timeout_sec=10.0)
        request = self.client.call_async.call_args.args[0]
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
        with patch.object(inverse_kinematics, "message_dict", return_value={}), \
                contextlib.redirect_stdout(io.StringIO()):
            inverse_kinematics.main([
                "1,2,3", "--rotation", "0,2,0,2", "--seed", "1,2,3,4,5,6",
                "--timeout", "2.5", "--group", "custom",
            ])
        ik = self.client.call_async.call_args.args[0].ik_request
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
            function = "call_kinematics" if module is forward_kinematics else "compute_ik"
            with self.subTest(args=args), patch.object(module, function) as call:
                with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
                    module.main(args)
                self.assertEqual(error.exception.code, 2)
                call.assert_not_called()

    def test_kinematics_output_option_is_forwarded(self):
        for output_format in ("json", "oneline", "pretty"):
            with self.subTest(output_format=output_format):
                with patch.object(forward_kinematics, "call_kinematics", return_value=0) as call:
                    forward_kinematics.main(["0,0,0,0,0,0", "--output", output_format])
                self.assertEqual(call.call_args.args[-1], output_format)
                with patch.object(inverse_kinematics, "message_dict", return_value={}), \
                        patch.object(inverse_kinematics, "print_output") as output:
                    inverse_kinematics.main(["1,2,3", "--output", output_format])
                output.assert_called_once_with({}, output_format)

    def test_ik_failure_returns_nonzero_and_shuts_down(self):
        self.ik_response.error_code.val = -31
        with patch.object(inverse_kinematics, "print_output") as output:
            self.assertEqual(inverse_kinematics.main(["1,2,3"]), 1)
        output.assert_not_called()
        self.node.destroy_node.assert_called_once()
        self.ros.shutdown.assert_called_once()


def cartesian_plan_request():
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=""),
        start_state=SimpleNamespace(is_diff=False),
        group_name="", link_name="", waypoints=[], max_step=0.0, jump_threshold=0.0,
        avoid_collisions=False,
    )


def motion_plan_request():
    return SimpleNamespace(motion_plan_request=SimpleNamespace(
        start_state=SimpleNamespace(is_diff=False),
        group_name="", pipeline_id="", planner_id="", num_planning_attempts=0,
        allowed_planning_time=0.0, max_velocity_scaling_factor=0.0,
        max_acceleration_scaling_factor=0.0, goal_constraints=[],
    ))


def trajectory_goal():
    return SimpleNamespace(trajectory=None, controller_names=[])


def pose_message():
    return SimpleNamespace(
        position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=0.0),
    )


class CartesianMotionTests(unittest.TestCase):
    SUCCESS = 1

    def setUp(self):
        self.path = SimpleNamespace(joint_trajectory=SimpleNamespace(
            joint_names=["first_joint", "second_joint"],
            points=[
                SimpleNamespace(positions=[0.1, 0.2]),
                SimpleNamespace(positions=[0.3, 0.4]),
            ],
        ))
        self.start_state = SimpleNamespace(is_diff=False)
        self.plan_response = SimpleNamespace(
            error_code=SimpleNamespace(val=self.SUCCESS), fraction=1.0,
            solution=self.path, start_state=self.start_state,
        )
        self.execute_response = SimpleNamespace(error_code=SimpleNamespace(val=self.SUCCESS))
        self.planner = Mock()
        self.planner.wait_for_service.return_value = True
        self.planner.call_async.return_value = Mock(
            done=Mock(return_value=True), result=Mock(return_value=self.plan_response),
        )
        self.fk_pose = pose_message()
        self.fk_pose.position.x = 0.4
        self.fk_pose.position.y = 0.0
        self.fk_pose.position.z = 0.5
        self.fk_pose.orientation.w = 1.0
        fk_response = SimpleNamespace(
            error_code=SimpleNamespace(val=self.SUCCESS),
            pose_stamped=[SimpleNamespace(pose=self.fk_pose)],
        )
        self.fk_client = Mock()
        self.fk_client.wait_for_service.return_value = True
        self.fk_client.call_async.return_value = Mock(
            done=Mock(return_value=True), result=Mock(return_value=fk_response),
        )
        self.ik_response = SimpleNamespace(
            error_code=SimpleNamespace(val=self.SUCCESS),
            solution=SimpleNamespace(joint_state=SimpleNamespace(
                name=["second_joint", "first_joint"], position=[0.6, -0.5],
            )),
        )
        self.ik_client = Mock()
        self.ik_client.wait_for_service.return_value = True
        self.ik_client.call_async.return_value = Mock(
            done=Mock(return_value=True), result=Mock(return_value=self.ik_response),
        )
        self.goal_handle = Mock()
        self.goal_handle.accepted = True
        self.goal_handle.get_result_async.return_value = Mock(
            done=Mock(return_value=True),
            result=Mock(return_value=SimpleNamespace(result=self.execute_response)),
        )
        self.executor = Mock()
        self.executor.wait_for_server.return_value = True
        self.executor.send_goal_async.return_value = Mock(
            done=Mock(return_value=True), result=Mock(return_value=self.goal_handle),
        )
        self.node = Mock()
        planner_type = SimpleNamespace(Request=cartesian_plan_request)
        motion_type = SimpleNamespace(Request=motion_plan_request)
        fk_type = SimpleNamespace(Request=fk_request)
        ik_type = SimpleNamespace(Request=ik_request)
        execute_type = SimpleNamespace(Goal=trajectory_goal)
        self.node.create_client.side_effect = lambda service, name: (
            self.fk_client if service is fk_type else
            self.ik_client if service is ik_type else self.planner
        )
        self.action_client = Mock(return_value=self.executor)
        self.ros = Mock()
        self.ros.create_node.return_value = self.node
        self.modules = patch.dict(sys.modules, {
            "rclpy": self.ros,
            "rclpy.action": SimpleNamespace(ActionClient=self.action_client),
            "geometry_msgs": SimpleNamespace(),
            "geometry_msgs.msg": SimpleNamespace(Pose=pose_message),
            "moveit_msgs": SimpleNamespace(),
            "moveit_msgs.msg": SimpleNamespace(
                MoveItErrorCodes=SimpleNamespace(SUCCESS=self.SUCCESS),
                Constraints=lambda: SimpleNamespace(
                    joint_constraints=[], position_constraints=[], orientation_constraints=[],
                ),
                JointConstraint=SimpleNamespace,
                PositionConstraint=lambda: SimpleNamespace(
                    header=SimpleNamespace(frame_id=""),
                    constraint_region=SimpleNamespace(primitives=[], primitive_poses=[]),
                ),
                OrientationConstraint=lambda: SimpleNamespace(header=SimpleNamespace(frame_id="")),
            ),
            "moveit_msgs.action": SimpleNamespace(ExecuteTrajectory=execute_type),
            "moveit_msgs.srv": SimpleNamespace(
                GetCartesianPath=planner_type, GetPositionFK=fk_type,
                GetPositionIK=ik_type, GetMotionPlan=motion_type,
            ),
            "shape_msgs": SimpleNamespace(),
            "shape_msgs.msg": SimpleNamespace(
                SolidPrimitive=type("SolidPrimitive", (), {"SPHERE": 2}),
            ),
        })
        self.modules.start()
        self.addCleanup(self.modules.stop)

    def run_cartesian(self, arguments, confirmation="n", output_format="pretty"):
        output = io.StringIO()
        with patch("builtins.input", return_value=confirmation) as prompt, \
                contextlib.redirect_stdout(output), contextlib.redirect_stderr(io.StringIO()):
            result = cartesian_motion.main(arguments)
        return result, output.getvalue(), prompt

    def test_default_request_previews_before_confirming_and_executes_arm_controller(self):
        def confirm_after_preview():
            self.assertIn("'fraction': 1.0", stdout.getvalue())
            self.assertIn("Joints (rad)", stdout.getvalue())
            self.assertIn("first_joint=0.1000", stdout.getvalue())
            self.assertIn("0.4000, 0.0000, 0.5000", stdout.getvalue())
            self.assertEqual(
                sum(line.startswith("| 1 ") for line in stdout.getvalue().splitlines()), 1,
            )
            self.assertEqual(
                sum(line.startswith("| 2 ") for line in stdout.getvalue().splitlines()), 1,
            )
            return "yes"

        stdout = io.StringIO()
        with patch("builtins.input", side_effect=confirm_after_preview) as prompt, \
                contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(io.StringIO()):
            result = cartesian_motion.main(["0.4,0,0.5"])

        self.assertEqual(result, 0)
        request = self.planner.call_async.call_args.args[0]
        self.assertEqual(request.header.frame_id, "world")
        self.assertTrue(request.start_state.is_diff)
        self.assertEqual((request.group_name, request.link_name), ("arm", "sixth_link"))
        self.assertEqual(request.max_step, 0.01)
        self.assertEqual(request.jump_threshold, 0.0)
        self.assertTrue(request.avoid_collisions)
        self.assertEqual(vars(request.waypoints[0].position), {"x": 0.4, "y": 0.0, "z": 0.5})
        self.assertEqual(vars(request.waypoints[0].orientation),
                         {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0})
        self.assertEqual(self.fk_client.call_async.call_count, 2)
        self.ik_client.call_async.assert_not_called()
        fk_requests = [call.args[0] for call in self.fk_client.call_async.call_args_list]
        self.assertEqual([request.robot_state.joint_state.name for request in fk_requests],
                         [["first_joint", "second_joint"]] * 2)
        self.assertEqual([request.robot_state.joint_state.position for request in fk_requests],
                         [[0.1, 0.2], [0.3, 0.4]])
        self.assertEqual([request.fk_link_names for request in fk_requests],
                         [["sixth_link"], ["sixth_link"]])
        self.assertEqual([request.header.frame_id for request in fk_requests], ["world", "world"])
        prompt.assert_called_once()
        execute = self.executor.send_goal_async.call_args.args[0]
        self.assertIs(execute.trajectory, self.path)
        self.assertEqual(execute.controller_names, ["trajectory_controller"])
        self.goal_handle.get_result_async.assert_called_once_with()
        self.action_client.assert_called_once_with(
            self.node, sys.modules["moveit_msgs.action"].ExecuteTrajectory,
            "/execute_trajectory",
        )
        self.assertIn("'execution': 'succeeded'", stdout.getvalue())

    def test_optional_rotation_normalization_and_overrides(self):
        result, output, _ = self.run_cartesian([
            "1,2,3", "--rotation", "0,0,2,2", "--frame", "base_link", "--group", "custom",
            "--link", "tool", "--max-step", "0.02", "--jump-threshold", "1.5",
            "--service", "/cartesian", "--execute-action", "/execute",
            "--controller", "custom_controller", "--timeout", "3", "--output", "json",
        ], confirmation="yes")
        self.assertEqual(result, 0)
        self.node.create_client.assert_any_call(
            sys.modules["moveit_msgs.srv"].GetCartesianPath, "/cartesian",
        )
        self.planner.wait_for_service.assert_called_once_with(timeout_sec=3.0)
        request = self.planner.call_async.call_args.args[0]
        self.assertEqual((request.header.frame_id, request.group_name, request.link_name),
                         ("base_link", "custom", "tool"))
        self.assertAlmostEqual(request.waypoints[0].orientation.z, 2 ** -0.5)
        self.assertAlmostEqual(request.waypoints[0].orientation.w, 2 ** -0.5)
        self.assertEqual((request.max_step, request.jump_threshold), (0.02, 1.5))
        output_records = [json.loads(line) for line in output.splitlines()]
        self.assertEqual(output_records, [
            {"fraction": 1.0},
            {"waypoint": 1,
             "joints": {"first_joint": 0.1, "second_joint": 0.2},
             "position": {"x": 0.4, "y": 0.0, "z": 0.5},
             "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
            {"waypoint": 2,
             "joints": {"first_joint": 0.3, "second_joint": 0.4},
             "position": {"x": 0.4, "y": 0.0, "z": 0.5},
             "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}},
            {"execution": "succeeded"},
        ])
        self.executor.wait_for_server.assert_called_once_with(timeout_sec=3.0)
        self.assertEqual(self.executor.send_goal_async.call_args.args[0].controller_names,
                         ["custom_controller"])
        self.fk_client.wait_for_service.assert_called_once_with(timeout_sec=3.0)

    def test_ompl_default_ik_matches_standalone_ik(self):
        with patch.object(inverse_kinematics, "message_dict", return_value={}), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(inverse_kinematics.main(["1,2,3", "--rotation", "0,0,2,2"]), 0)
        standalone = self.ik_client.call_async.call_args.args[0].ik_request
        self.ik_client.reset_mock()
        self.planner.call_async.return_value.result.return_value = SimpleNamespace(
            motion_plan_response=SimpleNamespace(
                error_code=SimpleNamespace(val=self.SUCCESS), trajectory=self.path,
            ),
        )
        result, _, _ = self.run_cartesian(["1,2,3", "--rotation", "0,0,2,2", "--planner", "ompl"])
        self.assertEqual(result, 0)
        self.ik_client.call_async.assert_called_once()
        motion = self.ik_client.call_async.call_args.args[0].ik_request
        self.assertEqual(standalone.pose_stamped.header.frame_id, "world")
        self.assertEqual(standalone.pose_stamped.header.frame_id, motion.pose_stamped.header.frame_id)
        self.assertEqual(vars(standalone.pose_stamped.pose.position), vars(motion.pose_stamped.pose.position))
        self.assertEqual(vars(standalone.pose_stamped.pose.orientation), vars(motion.pose_stamped.pose.orientation))
        self.assertEqual((standalone.group_name, standalone.ik_link_name, standalone.avoid_collisions),
                         (motion.group_name, motion.ik_link_name, motion.avoid_collisions))
        self.assertEqual(vars(standalone.timeout), vars(motion.timeout))
        self.assertTrue(standalone.robot_state.is_diff and motion.robot_state.is_diff)

    def test_all_planned_waypoints_are_displayed_without_a_point_limit(self):
        point_count = 128
        self.path.joint_trajectory.points = [
            SimpleNamespace(positions=[float(index), float(index + 1)])
            for index in range(point_count)
        ]
        result, output, _ = self.run_cartesian(["0.4,0,0.5"])
        self.assertEqual(result, 0)
        self.assertEqual(self.fk_client.call_async.call_count, point_count)
        self.assertNotIn("planned_waypoints", output)
        self.assertNotIn("displayed_waypoints", output)
        rows = [line for line in output.splitlines() if line.startswith("| ")]
        self.assertEqual(len(rows), point_count + 1)
        self.assertTrue(rows[1].startswith("| 1 "))
        self.assertTrue(rows[-1].startswith(f"| {point_count} "))

    def test_ompl_modes_request_ik_joint_goal_and_preserve_preview_and_execution(self):
        for mode, planner_id in (("rrt", "RRT"), ("ompl", ""), ("ompl", "RRTConnect")):
            with self.subTest(mode=mode, planner_id=planner_id):
                self.planner.reset_mock()
                self.executor.reset_mock()
                self.ik_client.reset_mock()
                self.planner.call_async.return_value.result.return_value = SimpleNamespace(
                    motion_plan_response=SimpleNamespace(
                        error_code=SimpleNamespace(val=self.SUCCESS), trajectory=self.path,
                    ),
                )
                arguments = [
                    "1,2,3", "--planner", mode, "--frame", "world", "--link", "tool",
                    "--group", "custom", "--ik-service", "/ik",
                    "--rotation", "0,0,2,2", "--planning-time", "3", "--timeout", "2.5",
                ]
                if mode == "ompl" and planner_id:
                    arguments += ["--planner-id", planner_id]
                result, output, prompt = self.run_cartesian(arguments, confirmation="yes")
                self.assertEqual(result, 0)
                self.node.create_client.assert_any_call(
                    sys.modules["moveit_msgs.srv"].GetMotionPlan, "/plan_kinematic_path",
                )
                self.node.create_client.assert_any_call(
                    sys.modules["moveit_msgs.srv"].GetPositionIK, "/ik",
                )
                self.ik_client.call_async.assert_called_once()
                ik = self.ik_client.call_async.call_args.args[0].ik_request
                self.assertEqual((ik.group_name, ik.ik_link_name), ("custom", "tool"))
                self.assertEqual(ik.pose_stamped.header.frame_id, "world")
                self.assertEqual(vars(ik.pose_stamped.pose.position),
                                 {"x": 1.0, "y": 2.0, "z": 3.0})
                self.assertAlmostEqual(ik.pose_stamped.pose.orientation.z, 2 ** -0.5)
                self.assertAlmostEqual(ik.pose_stamped.pose.orientation.w, 2 ** -0.5)
                self.assertTrue(ik.robot_state.is_diff)
                self.assertTrue(ik.avoid_collisions)
                self.assertEqual((ik.timeout.sec, ik.timeout.nanosec), (2, 500_000_000))
                request = self.planner.call_async.call_args.args[0].motion_plan_request
                self.assertTrue(request.start_state.is_diff)
                self.assertEqual((request.group_name, request.pipeline_id, request.planner_id),
                                 ("custom", "ompl", planner_id))
                self.assertEqual((request.num_planning_attempts, request.allowed_planning_time),
                                 (1, 3.0))
                goal = request.goal_constraints[0]
                self.assertEqual(goal.position_constraints, [])
                self.assertEqual(goal.orientation_constraints, [])
                self.assertEqual(
                    [(c.joint_name, c.position, c.tolerance_above, c.tolerance_below, c.weight)
                     for c in goal.joint_constraints],
                    [("second_joint", 0.6, 0.0001, 0.0001, 1.0),
                     ("first_joint", -0.5, 0.0001, 0.0001, 1.0)],
                )
                self.assertIn("Joints (rad)", output)
                self.assertNotIn("'fraction'", output)
                prompt.assert_called_once()
                self.assertIs(self.executor.send_goal_async.call_args.args[0].trajectory, self.path)

    def test_ik_failures_never_plan_preview_or_execute(self):
        cases = ("unavailable", "timeout", "no response", "failure", "empty",
                 "mismatched", "duplicate", "nonfinite")
        for case in cases:
            with self.subTest(case=case):
                self.ik_client.reset_mock()
                self.planner.reset_mock()
                self.ik_client.wait_for_service.return_value = case != "unavailable"
                future = self.ik_client.call_async.return_value
                future.done.return_value = case != "timeout"
                future.result.return_value = None if case == "no response" else self.ik_response
                self.ik_response.error_code.val = -31 if case == "failure" else self.SUCCESS
                joint_state = self.ik_response.solution.joint_state
                joint_state.name = {
                    "empty": [], "duplicate": ["first_joint", "first_joint"],
                }.get(case, ["first_joint", "second_joint"])
                joint_state.position = {
                    "empty": [], "mismatched": [0.1], "nonfinite": [0.1, float("nan")],
                }.get(case, [0.1, 0.2])
                result, output, prompt = self.run_cartesian(["0,0,0", "--planner", "ompl"], "yes")
                self.assertEqual(result, 1)
                self.assertEqual(output, "")
                self.planner.call_async.assert_not_called()
                self.fk_client.call_async.assert_not_called()
                self.action_client.assert_not_called()
                prompt.assert_not_called()

    def test_ompl_pose_goal_uses_pose_constraints_without_ik(self):
        for mode in ("ompl", "rrt"):
            with self.subTest(mode=mode):
                self.planner.call_async.return_value.result.return_value = SimpleNamespace(
                    motion_plan_response=SimpleNamespace(
                        error_code=SimpleNamespace(val=self.SUCCESS), trajectory=self.path,
                    ),
                )
                result, output, prompt = self.run_cartesian([
                    "1,2,3", "--planner", mode, "--ompl-goal", "pose",
                    "--frame", "base_link", "--link", "tool", "--rotation", "0,0,2,2",
                ])
                self.assertEqual(result, 0)
                self.ik_client.call_async.assert_not_called()
                goal = self.planner.call_async.call_args.args[0].motion_plan_request.goal_constraints[0]
                self.assertEqual(goal.joint_constraints, [])
                position, orientation = goal.position_constraints[0], goal.orientation_constraints[0]
                self.assertEqual((position.header.frame_id, position.link_name), ("base_link", "tool"))
                self.assertEqual(position.constraint_region.primitives[0].type, 2)
                self.assertEqual(position.constraint_region.primitives[0].dimensions, [0.001])
                self.assertEqual(vars(position.constraint_region.primitive_poses[0].position),
                                 {"x": 1.0, "y": 2.0, "z": 3.0})
                self.assertEqual((orientation.header.frame_id, orientation.link_name),
                                 ("base_link", "tool"))
                self.assertAlmostEqual(orientation.orientation.z, 2 ** -0.5)
                self.assertAlmostEqual(orientation.orientation.w, 2 ** -0.5)
                self.assertEqual((orientation.absolute_x_axis_tolerance,
                                  orientation.absolute_y_axis_tolerance,
                                  orientation.absolute_z_axis_tolerance), (0.01, 0.01, 0.01))
                self.assertEqual((position.weight, orientation.weight), (1.0, 1.0))
                self.assertIn("Joints (rad)", output)
                prompt.assert_called_once()

    def test_ompl_planning_failure_never_previews_or_executes(self):
        self.planner.call_async.return_value.result.return_value = SimpleNamespace(
            motion_plan_response=SimpleNamespace(error_code=SimpleNamespace(val=-1)),
        )
        result, output, prompt = self.run_cartesian(["0,0,0", "--planner", "rrt"], "yes")
        self.assertEqual(result, 1)
        self.assertEqual(output, "")
        prompt.assert_not_called()
        self.fk_client.call_async.assert_not_called()
        self.action_client.assert_not_called()

    def test_ompl_service_override_and_declined_execution(self):
        self.planner.call_async.return_value.result.return_value = SimpleNamespace(
            motion_plan_response=SimpleNamespace(
                error_code=SimpleNamespace(val=self.SUCCESS), trajectory=self.path,
            ),
        )
        result, _, _ = self.run_cartesian([
            "0,0,0", "--planner", "ompl", "--service", "/custom_planning",
        ], confirmation="n")
        self.assertEqual(result, 0)
        self.node.create_client.assert_any_call(
            sys.modules["moveit_msgs.srv"].GetMotionPlan, "/custom_planning",
        )
        self.action_client.assert_not_called()

    def test_ompl_timeout_never_previews_or_executes(self):
        self.planner.call_async.return_value.done.return_value = False
        result, output, prompt = self.run_cartesian(["0,0,0", "--planner", "ompl"], "yes")
        self.assertEqual(result, 1)
        self.assertEqual(output, "")
        prompt.assert_not_called()
        self.fk_client.call_async.assert_not_called()
        self.action_client.assert_not_called()

    def test_declining_never_sends_execution_action(self):
        for answer in ("", "n", "no", "nope"):
            with self.subTest(answer=answer):
                self.executor.reset_mock()
                self.action_client.reset_mock()
                self.fk_client.call_async.reset_mock()
                self.run_cartesian(["0.4,0,0.5"], confirmation=answer)
                self.executor.send_goal_async.assert_not_called()
                self.action_client.assert_not_called()

    def test_incomplete_or_failed_paths_are_not_displayed_or_executed(self):
        for fraction, code in ((0.5, self.SUCCESS), (float("nan"), self.SUCCESS), (1.0, -31)):
            with self.subTest(fraction=fraction, code=code):
                self.plan_response.fraction = fraction
                self.plan_response.error_code.val = code
                with contextlib.redirect_stderr(io.StringIO()), \
                        patch("builtins.input") as prompt, \
                        contextlib.redirect_stdout(io.StringIO()) as output:
                    self.assertEqual(cartesian_motion.main(["0.4,0,0.5"]), 1)
                prompt.assert_not_called()
                self.executor.send_goal_async.assert_not_called()
                self.assertEqual(output.getvalue(), "")
                self.assertNotIn("Joints (rad)", output.getvalue())
        self.node.destroy_node.assert_called()
        self.ros.shutdown.assert_called()

    def test_fk_failure_prevents_preview_confirmation_and_execution(self):
        self.fk_client.call_async.return_value.result.return_value.error_code.val = -31
        with contextlib.redirect_stderr(io.StringIO()), \
                contextlib.redirect_stdout(io.StringIO()) as output, \
                patch("builtins.input") as prompt:
            self.assertEqual(cartesian_motion.main(["0.4,0,0.5"]), 1)
        self.assertIn("'fraction': 1.0", output.getvalue())
        self.assertNotIn("Joints (rad)", output.getvalue())
        prompt.assert_not_called()
        self.action_client.assert_not_called()

    def test_execution_requires_accepted_goal_and_successful_result(self):
        with patch("builtins.input", return_value="y"), \
                contextlib.redirect_stderr(io.StringIO()), \
                contextlib.redirect_stdout(io.StringIO()):
            self.goal_handle.accepted = False
            self.assertEqual(cartesian_motion.main(["0.4,0,0.5"]), 1)
        self.goal_handle.get_result_async.assert_not_called()

        self.goal_handle.accepted = True
        self.execute_response.error_code.val = -31
        with patch("builtins.input", return_value="y"), \
                contextlib.redirect_stderr(io.StringIO()), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cartesian_motion.main(["0.4,0,0.5"]), 1)

    def test_invalid_rotation_and_step_are_rejected(self):
        for arguments in (
            ["0,0,0", "--rotation", "0,0,0,0"],
            ["0,0,0", "--rotation", "0,0,nan,1"],
            ["0,0,0", "--max-step", "0"],
            ["0,0,0", "--jump-threshold", "-1"],
            ["0,0,0", "--output", "invalid"],
            ["0,0,0", "--planner", "cartesian", "--planner-id", "RRT"],
            ["0,0,0", "--planner", "rrt", "--planner-id", "RRT"],
            ["0,0,0", "--planner", "ompl", "--planner-id", ""],
            ["0,0,0", "--planner", "ompl", "--planning-time", "0"],
            ["0,0,0", "--ompl-goal", "pose"],
        ):
            with self.subTest(arguments=arguments), \
                    contextlib.redirect_stderr(io.StringIO()), \
                    self.assertRaises(SystemExit) as error:
                cartesian_motion.main(arguments)
            self.assertEqual(error.exception.code, 2)
        self.node.create_client.assert_not_called()


class PlanningLaunchTests(unittest.TestCase):
    def test_move_group_launches_register_ompl_planners_for_arm(self):
        for launch_file, launch_generator in (
            ("move_group.launch.py", "generate_move_group_launch"),
            ("demo.launch.py", "generate_demo_launch"),
        ):
            for existing in (None, ["custom"]):
                with self.subTest(launch_file=launch_file, existing=existing):
                    ompl = {"planner_configs": {"RRT": {}, "RRTConnect": {}, "PRM": {}}}
                    if existing is not None:
                        ompl["arm"] = {"planner_configs": existing}
                    config = SimpleNamespace(planning_pipelines={"ompl": ompl})
                    builder = Mock()
                    builder.return_value.to_moveit_configs.return_value = config
                    generate = Mock(return_value="launch")
                    modules = {
                        "moveit_configs_utils": SimpleNamespace(MoveItConfigsBuilder=builder),
                        "moveit_configs_utils.launches": SimpleNamespace(**{launch_generator: generate}),
                    }
                    path = Path(__file__).resolve().parents[1] / "launch" / launch_file
                    with patch.dict(sys.modules, modules):
                        launch = runpy.run_path(str(path))
                        self.assertEqual(launch["generate_launch_description"](), "launch")
                    self.assertEqual(
                        ompl["arm"]["planner_configs"],
                        existing if existing is not None else ["RRT", "RRTConnect", "PRM"],
                    )
                    generate.assert_called_once_with(config)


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
