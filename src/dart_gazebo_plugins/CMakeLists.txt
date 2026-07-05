cmake_minimum_required(VERSION 3.8)
project(dart_gazebo_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(dart_projectile_velocity_plugin SHARED
  src/dart_projectile_velocity_plugin.cpp
)
target_compile_features(dart_projectile_velocity_plugin PUBLIC cxx_std_17)
ament_target_dependencies(dart_projectile_velocity_plugin
  gazebo_dev
  gazebo_ros
  geometry_msgs
  rclcpp
  std_msgs
)

install(TARGETS dart_projectile_velocity_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_libraries(dart_projectile_velocity_plugin)
ament_export_dependencies(
  gazebo_dev
  gazebo_ros
  geometry_msgs
  rclcpp
  std_msgs
)

ament_package()
