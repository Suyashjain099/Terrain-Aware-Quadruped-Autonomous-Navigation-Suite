cmake_minimum_required(VERSION 3.16)
project(strider_planner)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# 1. Pure C++20 planning & control library (zero ROS dependencies)
add_library(strider_planner_lib STATIC
  src/astar_planner.cpp
  src/local_controller.cpp
)
target_include_directories(strider_planner_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(strider_planner_lib PRIVATE -Wall -Wextra -Wpedantic)

# 2. Thin ROS 2 wrapper node
add_executable(planner_node
  src/planner_node.cpp
)
target_link_libraries(planner_node strider_planner_lib)
ament_target_dependencies(planner_node
  geometry_msgs
  nav_msgs
  rclcpp
  std_msgs
)
target_compile_options(planner_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS strider_planner_lib
  ARCHIVE DESTINATION lib
)
install(TARGETS planner_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)

  ament_add_gtest(test_planner test/test_planner.cpp)
  target_link_libraries(test_planner strider_planner_lib)

  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
