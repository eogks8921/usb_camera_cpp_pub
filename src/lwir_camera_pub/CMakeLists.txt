cmake_minimum_required(VERSION 3.8)
project(lwir_camera_pub)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3 -march=native -Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(lwir_camera_publisher
  src/lwir_camera_publisher.cpp
)

ament_target_dependencies(lwir_camera_publisher
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
)

target_include_directories(lwir_camera_publisher PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(lwir_camera_publisher
  ${OpenCV_LIBRARIES}
)

install(TARGETS
  lwir_camera_publisher
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()