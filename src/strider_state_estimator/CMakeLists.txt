cmake_minimum_required(VERSION 3.16)
project(strider_state_estimator)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(strider_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# 1. Pure C++20 ESKF library (zero ROS dependencies)
add_library(strider_eskf STATIC
  src/eskf.cpp
)
target_include_directories(strider_eskf PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(strider_eskf PUBLIC Eigen3::Eigen)
target_compile_options(strider_eskf PRIVATE -Wall -Wextra -Wpedantic)

# 2. Thin ROS 2 wrapper node
add_executable(state_estimator_node
  src/state_estimator_node.cpp
)
target_link_libraries(state_estimator_node strider_eskf)
ament_target_dependencies(state_estimator_node
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  std_msgs
  strider_msgs
  tf2_ros
)
target_compile_options(state_estimator_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS strider_eskf
  ARCHIVE DESTINATION lib
)
install(TARGETS state_estimator_node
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
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(test_eskf test/test_eskf.cpp)
  target_link_libraries(test_eskf strider_eskf)

  add_launch_test(test/test_state_estimator_launch.py)

  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
