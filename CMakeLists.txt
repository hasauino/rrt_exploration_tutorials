cmake_minimum_required(VERSION 3.20)
project(rrt_exploration_tutorials NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch params rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)
install(FILES LICENSE LICENSE.Apache-2.0
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
