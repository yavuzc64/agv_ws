cmake_minimum_required(VERSION 3.8)
project(agv_nav_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/arc_collision.cpp
  src/breadcrumb.cpp
  src/cusum.cpp
  src/geometry.cpp
  src/path_handler.cpp
  src/pivot_controller.cpp
  src/pure_pursuit.cpp
  src/recovery_primitives.cpp
  src/scan_conversion.cpp
  src/scan_shift.cpp
  src/slew_limiter.cpp
  src/speed_envelope.cpp
  src/tracking_fsm.cpp
  src/velocity_scaler.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  foreach(module
      arc_collision breadcrumb cusum geometry path_handler pivot_controller pure_pursuit
      recovery_primitives scan_shift slew_limiter
      speed_envelope tracking_fsm velocity_scaler)
    ament_add_gtest(test_${module} test/unit/test_${module}.cpp)
    target_link_libraries(test_${module} ${PROJECT_NAME})
  endforeach()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
