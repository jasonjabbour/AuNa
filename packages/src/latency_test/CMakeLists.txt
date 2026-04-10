cmake_minimum_required(VERSION 3.8)
project(latency_test)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(latency_pub src/latency_pub.cpp)
ament_target_dependencies(latency_pub rclcpp sensor_msgs)

add_executable(latency_sub src/latency_sub.cpp)
ament_target_dependencies(latency_sub rclcpp sensor_msgs)

install(TARGETS latency_pub latency_sub
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
