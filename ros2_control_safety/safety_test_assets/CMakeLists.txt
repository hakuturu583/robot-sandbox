cmake_minimum_required(VERSION 3.16)
project(safety_test_assets LANGUAGES CXX)
find_package(ament_cmake REQUIRED)
set(DEPS controller_interface pluginlib rclcpp realtime_tools std_msgs)
foreach(d IN ITEMS ${DEPS})
  find_package(${d} REQUIRED)
endforeach()

# TEST ONLY controller plugin (raw value injection).
add_library(${PROJECT_NAME} SHARED src/raw_injector_controller.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME} PUBLIC controller_interface::controller_interface
  pluginlib::pluginlib rclcpp::rclcpp realtime_tools::realtime_tools ${std_msgs_TARGETS})
pluginlib_export_plugin_description_file(controller_interface plugins.xml)

install(TARGETS ${PROJECT_NAME} ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
ament_package()
