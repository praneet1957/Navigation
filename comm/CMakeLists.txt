cmake_minimum_required(VERSION 3.16)
project(comm)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)


find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(comm src/comm.cpp)
target_include_directories(comm PUBLIC include)
ament_target_dependencies(comm PUBLIC rclcpp sensor_msgs nav_msgs geometry_msgs tf2_ros)
target_link_libraries(comm PUBLIC parameters estimator)
