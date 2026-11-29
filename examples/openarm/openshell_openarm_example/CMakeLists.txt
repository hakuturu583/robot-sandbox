cmake_minimum_required(VERSION 3.16)
project(openshell_openarm_example NONE)
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config description dora rviz sim DESTINATION share/${PROJECT_NAME})
install(PROGRAMS dora/observation.py dora/command.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  # ROS 2 level tests (no containers needed).
  foreach(t test_bringup test_safety_filters test_watchdog)
    add_launch_test(test/${t}.py TIMEOUT 300)
  endforeach()
  # test_dora_bridge.py and test_isolation.py need the container runtime; they are run by
  # tests/run_e2e.sh (pytest) and skipped by colcon.
endif()
ament_package()
