cmake_minimum_required(VERSION 3.16)
project(strider_traversability)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(strider_msgs REQUIRED)

# 1. Pure C++20 library (zero ROS dependencies)
add_library(traversability_lib STATIC
  src/traversability_analyzer.cpp
)
target_include_directories(traversability_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(traversability_lib PUBLIC Eigen3::Eigen)
target_compile_options(traversability_lib PRIVATE -Wall -Wextra -Wpedantic)

# 2. Thin ROS 2 wrapper node
add_executable(traversability_node
  src/traversability_node.cpp
)
target_link_libraries(traversability_node traversability_lib)
ament_target_dependencies(traversability_node
  nav_msgs
  rclcpp
  sensor_msgs
  strider_msgs
)
target_compile_options(traversability_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS traversability_lib
  ARCHIVE DESTINATION lib
)
install(TARGETS traversability_node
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

  ament_add_gtest(test_traversability test/test_traversability.cpp)
  target_link_libraries(test_traversability traversability_lib)

  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
