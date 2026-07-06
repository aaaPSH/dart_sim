cmake_minimum_required(VERSION 3.8)
project(dart_guidance)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(dart_guidance_node
  src/dart_guidance_node.cpp
)
target_compile_features(dart_guidance_node PUBLIC cxx_std_17)
ament_target_dependencies(dart_guidance_node
  cv_bridge
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
)
target_link_libraries(dart_guidance_node
  ${OpenCV_LIBS}
)

install(TARGETS dart_guidance_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
