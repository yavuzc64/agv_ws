cmake_minimum_required(VERSION 3.8)
project(agv_recovery)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(agv_nav_core REQUIRED)
find_package(agv_nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# ROS'suz cekirdek: donus manevrasi ve yon secimi.
add_library(${PROJECT_NAME}_core src/turn_around.cpp src/stuck_ladder.cpp src/gate_pass.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC agv_nav_core::agv_nav_core)

add_executable(${PROJECT_NAME} src/recovery_node.cpp)
target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_core)
ament_target_dependencies(${PROJECT_NAME}
  agv_nav_msgs geometry_msgs nav2_util nav_msgs rcl_interfaces rclcpp rclcpp_action
  rclcpp_lifecycle sensor_msgs std_msgs tf2 tf2_ros)

install(TARGETS ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS ${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_gtest(test_turn_around test/unit/test_turn_around.cpp)
  target_link_libraries(test_turn_around ${PROJECT_NAME}_core)
  ament_add_gtest(test_stuck_ladder test/unit/test_stuck_ladder.cpp)
  target_link_libraries(test_stuck_ladder ${PROJECT_NAME}_core)
  ament_add_gtest(test_gate_pass test/unit/test_gate_pass.cpp)
  target_link_libraries(test_gate_pass ${PROJECT_NAME}_core)
endif()

ament_package()
