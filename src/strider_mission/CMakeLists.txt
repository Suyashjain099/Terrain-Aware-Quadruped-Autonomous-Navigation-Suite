cmake_minimum_required(VERSION 3.16)
project(strider_mission)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(strider_msgs REQUIRED)

# 1. Pure C++20 FSM library (zero ROS dependencies)
add_library(mission_fsm_lib STATIC
  src/mission_fsm.cpp
)
target_include_directories(mission_fsm_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(mission_fsm_lib PRIVATE -Wall -Wextra -Wpedantic)

# 2. Thin ROS 2 Lifecycle Node wrapper
add_executable(mission_node
  src/mission_node.cpp
)
target_link_libraries(mission_node mission_fsm_lib)
ament_target_dependencies(mission_node
  geometry_msgs
  lifecycle_msgs
  nav_msgs
  rclcpp
  rclcpp_lifecycle
  std_msgs
  strider_msgs
)
target_compile_options(mission_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS mission_fsm_lib
  ARCHIVE DESTINATION lib
)
install(TARGETS mission_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)

  ament_add_gtest(test_mission_fsm test/test_mission_fsm.cpp)
  target_link_libraries(test_mission_fsm mission_fsm_lib)

  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
