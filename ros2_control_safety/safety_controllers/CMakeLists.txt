cmake_minimum_required(VERSION 3.16)
project(safety_controllers LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)
endif()

find_package(ament_cmake REQUIRED)
set(DEPS controller_interface diagnostic_msgs filters hardware_interface pluginlib rclcpp
  rclcpp_lifecycle realtime_tools safety_interfaces safety_model safety_msgs std_srvs)
foreach(d IN ITEMS ${DEPS})
  find_package(${d} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED
  src/safety_controller.cpp
  src/safety_filter_chain.cpp
  src/safe_stop_strategy.cpp
  src/ingress_monitor.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  safety_interfaces::safety_interfaces
  safety_model::safety_model
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  filters::filter_base
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  ${diagnostic_msgs_TARGETS}
  ${std_srvs_TARGETS}
  ${safety_msgs_TARGETS})

pluginlib_export_plugin_description_file(controller_interface safety_controllers.xml)
pluginlib_export_plugin_description_file(safety_controllers safe_stop_strategies.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_controller_utils test/test_controller_utils.cpp)
  target_link_libraries(test_controller_utils ${PROJECT_NAME})
endif()

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
