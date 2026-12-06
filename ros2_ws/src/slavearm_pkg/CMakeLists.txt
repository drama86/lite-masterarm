cmake_minimum_required(VERSION 3.12)
project(slavearm_pkg)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(teleop_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/HalArmmotor.msg"
  "msg/CanFrameManipulator.msg"
  "srv/HalArmmotorSrv.srv"
  DEPENDENCIES builtin_interfaces
)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(manipulator_driver src/manipulator_node.cpp src/safety_manager.cpp)
ament_target_dependencies(manipulator_driver
  rclcpp rclcpp_lifecycle lifecycle_msgs std_msgs std_srvs
  sensor_msgs geometry_msgs trajectory_msgs teleop_interfaces)
target_link_libraries(manipulator_driver "${cpp_typesupport_target}" Threads::Threads)

add_executable(can_manager src/can_manager_node.cpp src/can_driver.cpp)
ament_target_dependencies(can_manager rclcpp builtin_interfaces)
target_link_libraries(can_manager "${cpp_typesupport_target}" Threads::Threads)

set(arm_targets manipulator_driver can_manager)
foreach(target IN LISTS arm_targets)
  target_include_directories(${target} PRIVATE include)
endforeach()

ament_get_python_install_dir(PYTHON_INSTALL_DIR)
# Separate namespace from rosidl-generated slavearm_pkg messages.
install(DIRECTORY python/slavearm_runtime DESTINATION "${PYTHON_INSTALL_DIR}"
        PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/ad10_teleop.py scripts/teleop_agent.py DESTINATION lib/${PROJECT_NAME})

install(TARGETS ${arm_targets} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime rclcpp rclcpp_lifecycle
  lifecycle_msgs builtin_interfaces std_msgs std_srvs sensor_msgs geometry_msgs trajectory_msgs)
ament_package()
