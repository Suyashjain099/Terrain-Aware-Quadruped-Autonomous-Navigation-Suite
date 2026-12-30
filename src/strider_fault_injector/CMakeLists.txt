cmake_minimum_required(VERSION 3.16)
project(strider_fault_injector)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(strider_msgs REQUIRED)

# 1. Pure C++20 library (zero ROS dependencies)
add_library(fault_engine STATIC
  src/fault_engine.cpp
)
target_include_directories(fault_engine PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(fault_engine PRIVATE -Wall -Wextra -Wpedantic)

# 2. Thin ROS 2 wrapper node
add_executable(fault_injector_node
  src/fault_injector_node.cpp
)
target_link_libraries(fault_injector_node fault_engine)
ament_target_dependencies(fault_injector_node
  nav_msgs
  rclcpp
  sensor_msgs
  strider_msgs
)
target_compile_options(fault_injector_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS fault_engine
  ARCHIVE DESTINATION lib
)
install(TARGETS fault_injector_node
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

  ament_add_gtest(test_fault_engine test/test_fault_engine.cpp)
  target_link_libraries(test_fault_engine fault_engine)

  add_launch_test(test/test_fault_injector_launch.py)

  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
