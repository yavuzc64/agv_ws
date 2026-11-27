cmake_minimum_required(VERSION 3.8)
project(roboteq_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)

# ROS-independent core: serial port, Roboteq protocol, controller client, kinematics.
add_library(${PROJECT_NAME}_core
  src/serial_port.cpp
  src/protocol.cpp
  src/roboteq_client.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC Threads::Threads)

add_executable(roboteq_node src/roboteq_node.cpp)
target_link_libraries(roboteq_node ${PROJECT_NAME}_core)
ament_target_dependencies(roboteq_node
  rclcpp geometry_msgs nav_msgs sensor_msgs diagnostic_msgs std_msgs std_srvs tf2_ros)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_core
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS roboteq_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  target_link_libraries(test_protocol ${PROJECT_NAME}_core)
  ament_add_gtest(test_diff_drive test/test_diff_drive.cpp)
  target_link_libraries(test_diff_drive ${PROJECT_NAME}_core)
  ament_add_gtest(test_client test/test_client.cpp TIMEOUT 120)
  target_link_libraries(test_client ${PROJECT_NAME}_core)
  # Hardware-free end-to-end runs: roboteq_node against a pty-backed fake controller.
  add_executable(fake_roboteq test/fake_roboteq_main.cpp)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Threads)
ament_package()
