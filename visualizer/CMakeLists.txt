cmake_minimum_required(VERSION 3.16)
project(visualizer)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_library(mapping_visualizer src/visualizer.cpp)
target_include_directories(mapping_visualizer PUBLIC include)
target_link_libraries(mapping_visualizer PUBLIC utilities parameters comm)
ament_target_dependencies(mapping_visualizer PUBLIC
    rclcpp std_msgs visualization_msgs nav_msgs geometry_msgs)

# Compatibility for existing target consumers.
add_library(octree_visualizer ALIAS mapping_visualizer)
