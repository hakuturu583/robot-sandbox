cmake_minimum_required(VERSION 3.16)
project(safety_model LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)
endif()

find_package(ament_cmake REQUIRED)
set(DEPS hardware_interface joint_limits rclcpp safety_interfaces urdf)
foreach(d IN ITEMS ${DEPS})
  find_package(${d} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED src/robot_model_builder.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  safety_interfaces::safety_interfaces
  hardware_interface::hardware_interface
  joint_limits::joint_limits
  rclcpp::rclcpp
  urdf::urdf)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(safety_test_assets REQUIRED)
  ament_add_gtest(test_robot_model_builder test/test_robot_model_builder.cpp)
  target_link_libraries(test_robot_model_builder ${PROJECT_NAME})
  target_compile_definitions(test_robot_model_builder PRIVATE
    TEST_URDF="${safety_test_assets_DIR}/../urdf/two_joint_robot.urdf")
endif()

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
