# Zebra Zero MoveIt scripts

Build the package and source your ROS 2 workspace before running the scripts.
All scripts use Python 3 and are installed for `ros2 run moveit_zebra_zero`.
The servo helpers retain their ROS 2 CLI commands and require a running Servo
node. The kinematics clients require MoveIt's `move_group` node.

## Output formats

Every command accepts `--output pretty|json|oneline`; the default is `pretty`.
`pretty` prints readable Python-style structures, `json` emits JSON objects,
and `oneline` emits a single `key=value` line with JSON-encoded values.
JSON output is newline-delimited: each line is a separate JSON object, including
for commands that run continuously. Errors and ROS logging are written to stderr.

The FK and IK results contain the complete ROS response fields. The Servo
helpers that wrap the ROS CLI report each line of its output as an `output`
string (they do not parse it into ROS fields). `servo_status.py` first emits a
`code` and `description` object, then emits the pause-topic output lines. The
MoveIt example client emits events and the initial pose. ROS libraries and
external tools may still write their own diagnostics.

```console
ros2 run moveit_zebra_zero forward_kinematics.py 0,0,0,0,0,0 --output json
ros2 run moveit_zebra_zero servo_twist.py --output oneline --once
```

## Servo helpers

The former `.sh` scripts are now `.py` scripts with the same base names:
`activate_joint_jog.py`, `activate_twist.py`, `activate_pose.py`,
`jog_joint.py`, `servo_pose.py`, `servo_twist.py`, and `servo_status.py`.
Their command types, topics, and example commands are unchanged.
`servo_twist.py` forwards arguments to `ros2 topic pub`, for example:

```console
ros2 run moveit_zebra_zero activate_twist.py
ros2 run moveit_zebra_zero servo_twist.py --once
```

Without arguments, `servo_twist.py` publishes continuously, as before.
`servo_status.py` reads one status code, prints its description, then reads one
message from `/servo/pause_servo`.

## Forward kinematics

Supply six comma-separated joint angles in radians, ordered from `first_joint`
through `sixth_joint`. The default service is `/compute_fk`, reference frame is
`world`, and target link is `sixth_link`.

```console
ros2 run moveit_zebra_zero forward_kinematics.py 0,1.57,-1.57,0,-1.57,0
```

## Inverse kinematics

Supply a comma-separated position in metres. Optionally supply a quaternion
in `x,y,z,w` order using `--rotation`; it is normalized before the request.
Omitting rotation requests the identity orientation, not unconstrained orientation.
The default service is `/compute_ik` and planning group is `arm`. Collision
checking is enabled. Without `--seed`, the request uses MoveIt's current robot
state; a seed supplies six starting joint angles in the same order as FK.

```console
ros2 run moveit_zebra_zero inverse_kinematics.py 0.45,0,0.2
ros2 run moveit_zebra_zero inverse_kinematics.py 0.45,0,0.2 --rotation 0,0.7071,0,0.7071
```

Both kinematics scripts accept `--service`, `--frame`, `--link`, and `--timeout`
(seconds, default 10). IK also accepts `--group` and `--seed`.
For positional lists beginning with a minus sign, use `--` before the list
(after any options), for example `forward_kinematics.py -- -0.1,0,0,0,0,0`.
For option lists beginning with a minus sign, use `=`, for example
`--rotation=-0.7071,0,0,0.7071` or `--seed=-0.1,0,0,0,0,0`.
Successful calls print the full ROS response fields, including the FK pose or IK
joint solution. Invalid input, unavailable services, timeouts, and MoveIt failure
codes exit nonzero.

## Cartesian motion

`cartesian_motion.py` plans a straight Cartesian path from the current robot
state to a target position in metres. Rotation is an optional quaternion in
`x,y,z,w` order and defaults to `0,0,0,1`. The script displays the complete path
as a table with one row per trajectory waypoint: joint values in radians and
the end-effector position and orientation computed with forward kinematics.
The preview does not truncate the path. `--max-step` controls the planner's
Cartesian sampling density (the default is `0.01` metres). Use a smaller value, such as
`--max-step 0.001`, to request denser Cartesian sampling. MoveIt may resample
the trajectory when adding timing, so this does not guarantee more returned
points.
Only after this preview does it ask for confirmation. Only `y` or `yes` executes
the path; all other input, including an empty response, cancels. Incomplete
paths or FK failures are never executed.
Execution uses MoveIt's trajectory execution action and the configured default
`trajectory_controller`.

```console
ros2 run moveit_zebra_zero cartesian_motion.py 0.4,0,0.5
ros2 run moveit_zebra_zero cartesian_motion.py 0.4,0,0.5 --rotation 0,0,0,1 --output json
ros2 run moveit_zebra_zero cartesian_motion.py 0.4,0,0.5 --planner rrt
ros2 run moveit_zebra_zero cartesian_motion.py 0.4,0,0.5 --planner ompl --planner-id RRTConnect
ros2 run moveit_zebra_zero cartesian_motion.py 0.4,0,0.5 --planner ompl --ompl-goal pose
```

`--planner cartesian` is the default and plans a straight Cartesian path.
`--planner rrt` requests OMPL's RRT planner, and `--planner ompl` uses the
OMPL pipeline's default planner. Set `--planner-id` with `--planner ompl` to
choose another configured OMPL planner, such as `RRTConnect`, `RRTstar`, or
`PRM`. The bundled MoveIt launch files register the available OMPL planner
configurations for `arm`; restart `move_group` after rebuilding. If using a
different MoveIt configuration, ensure the requested planner is registered:
MoveIt may otherwise fall back to its default planner.

By default, OMPL uses `--ompl-goal joint`: it calls the collision-aware IK
service once for the target pose, then plans to the resulting joint
configuration with a tolerance of 0.0001 radians per joint. If IK fails, no
plan is requested. `--ik-service` overrides the default `/compute_ik` service.
With `--ompl-goal pose`, MoveIt plans using pose constraints (0.001 m position
radius and 0.01 rad orientation tolerances) instead of an explicit IK call.
Both options work with `--planner ompl` and `--planner rrt`, and neither
guarantees a straight Cartesian path.
`--planning-time` controls the OMPL planning budget
(default 5 seconds); use a larger `--timeout` if the service needs more time.
Both planning modes show the same FK waypoint preview and require confirmation.
`--max-step` and `--jump-threshold` apply only to Cartesian planning.

The defaults are frame `world`, group `arm`, end-effector link `sixth_link`,
Cartesian step `0.01` metres, collision checking enabled, and disabled joint
jump threshold (`0`). Override them with `--frame`, `--group`, `--link`,
`--max-step`, `--jump-threshold`, `--service`, `--fk-service`,
`--execute-action`, and `--controller` as needed.
