cmake_minimum_required(VERSION 3.8)
project(masterarm_pkg)

find_package(ament_cmake REQUIRED)
find_package(teleop_interfaces REQUIRED)

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS src/main.py src/teleop_client.py DESTINATION lib/${PROJECT_NAME})
install(FILES src/can_controller.py src/hardware_ros.py src/master_hardware.py
  src/package_layout.py src/teleop_panel.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME teleop_core
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../../tests/test_teleop_core.py)
  set_tests_properties(teleop_core PROPERTIES TIMEOUT 120)
endif()

ament_package()
