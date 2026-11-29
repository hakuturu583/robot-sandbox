cmake_minimum_required(VERSION 3.16)
project(safety_filters LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)
endif()

find_package(ament_cmake REQUIRED)
set(DEPS filters pluginlib rclcpp safety_interfaces)
foreach(d IN ITEMS ${DEPS})
  find_package(${d} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED src/safety_filters.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  safety_interfaces::safety_interfaces filters::filter_base pluginlib::pluginlib rclcpp::rclcpp)

# Plugins are registered for the base class package "filters" (ros/filters convention).
pluginlib_export_plugin_description_file(filters safety_filters.xml)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_filters test/test_safety_filters.cpp)
  target_link_libraries(test_safety_filters ${PROJECT_NAME} filters::filter_chain)
endif()

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${DEPS})
ament_package()
