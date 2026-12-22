cmake_minimum_required(VERSION 3.8)
project(agv_local_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(agv_nav_core REQUIRED)
find_package(agv_nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/agv_controller.cpp
  src/costmap_guard.cpp
  src/planner_params.cpp
  src/stall_guard.cpp
  src/zone_map.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} agv_nav_core::agv_nav_core)
ament_target_dependencies(${PROJECT_NAME}
  agv_nav_msgs geometry_msgs nav2_core nav2_costmap_2d nav2_msgs nav2_util nav_msgs pluginlib
  rcl_interfaces rclcpp rclcpp_lifecycle tf2_ros)

pluginlib_export_plugin_description_file(nav2_core agv_local_planner_plugin.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(FILES agv_local_planner_plugin.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
  foreach(module costmap_guard planner_params stall_guard zone_map)
    ament_add_gtest(test_${module} test/unit/test_${module}.cpp)
    target_link_libraries(test_${module} ${PROJECT_NAME})
  endforeach()
endif()

ament_package()
