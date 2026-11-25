cmake_minimum_required(VERSION 3.8)
project(agv_motion_health)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(agv_nav_core REQUIRED)
find_package(agv_nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# ROS'suz cekirdek: artiklar, CUSUM, siniflandirma ve tarama karsilastirmali patinaj.
add_library(${PROJECT_NAME}_core
  src/health_logic.cpp
  src/scan_motion_estimator.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC agv_nav_core::agv_nav_core)

add_executable(${PROJECT_NAME} src/motion_health_node.cpp)
target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_core)
ament_target_dependencies(${PROJECT_NAME}
  agv_nav_msgs geometry_msgs nav_msgs rcl_interfaces rclcpp sensor_msgs tf2 tf2_ros)

install(TARGETS ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS ${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan_motion_estimator test/unit/test_scan_motion_estimator.cpp)
  target_link_libraries(test_scan_motion_estimator ${PROJECT_NAME}_core)
  ament_add_gtest(test_health_logic test/unit/test_health_logic.cpp)
  target_link_libraries(test_health_logic ${PROJECT_NAME}_core)
endif()

ament_package()
