cmake_minimum_required(VERSION 3.16)
project(strider_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  config
  launch
  rviz
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
