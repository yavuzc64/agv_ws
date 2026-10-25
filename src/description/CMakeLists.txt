cmake_minimum_required(VERSION 3.8)
project(description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  meshes
  rviz
  urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # CONVENTIONS.md 4.1 requires Google-style docstrings; the automatic pep257 test uses the
  # "ament" convention, which rejects Google sections, so it is replaced below.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_pep257)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pep257 REQUIRED)
  ament_pep257(--convention google)
endif()

ament_package()
