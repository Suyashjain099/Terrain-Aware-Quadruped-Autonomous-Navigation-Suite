cmake_minimum_required(VERSION 3.16)
project(strider_elevation_map)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# 1. Pure C++20 library (zero ROS dependencies)
add_library(elevation_map_lib STATIC
  src/elevation_map.cpp
)
target_include_directories(elevation_map_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(elevation_map_lib PUBLIC Eigen3::Eigen)
target_compile_options(elevation_map_lib PRIVATE -Wall -Wextra -Wpedantic)

# 2. Thin ROS 2 wrapper node
add_executable(elevation_map_node
  src/elevation_map_node.cpp
)
target_link_libraries(elevation_map_node elevation_map_lib)
ament_target_dependencies(elevation_map_node
  nav_msgs
  rclcpp
  sensor_msgs
  tf2_ros
)
target_compile_options(elevation_map_node PRIVATE -Wall -Wextra -Wpedantic)

install(TARGETS elevation_map_lib
  ARCHIVE DESTINATION lib
)
install(TARGETS elevation_map_node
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

  ament_add_gtest(test_elevation_map test/test_elevation_map.cpp)
  target_link_libraries(test_elevation_map elevation_map_lib)

  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
