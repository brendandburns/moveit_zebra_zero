cmake_minimum_required(VERSION 3.22)
project(moveit_zebra_zero)

find_package(ament_cmake REQUIRED)

ament_package()

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "setup_assistant.launch" EXCLUDE)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/client.py
  scripts/activate_joint_jog.py
  scripts/activate_pose.py
  scripts/activate_twist.py
  scripts/jog_joint.py
  scripts/servo_pose.py
  scripts/servo_status.py
  scripts/servo_twist.py
  scripts/forward_kinematics.py
  scripts/inverse_kinematics.py
  scripts/cartesian_motion.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES scripts/robot_cli.py DESTINATION lib/${PROJECT_NAME})
