cmake_minimum_required(VERSION 3.8)
project(teleop_interfaces)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TeleopCommand.msg" "msg/TeleopFeedback.msg" "msg/TeleopStatus.msg"
  "msg/MasterTorque.msg" "msg/JointSample.msg" "msg/ArmCommand.msg" "srv/ManageTeleop.srv"
  "msg/TeleopAgentStatus.msg" "srv/ControlTeleopAgent.srv"
  DEPENDENCIES builtin_interfaces)
# Separate Python namespace: do not overwrite rosidl's teleop_interfaces package.
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(DIRECTORY python/teleop_core DESTINATION "${PYTHON_INSTALL_DIR}")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
