cmake_minimum_required(VERSION 3.16)
project(visualizer)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(octree_visualizer src/octreeVisualizer.cpp)
target_include_directories(octree_visualizer PUBLIC include ../mapper/include)
target_link_libraries(octree_visualizer PUBLIC octree parameters)
ament_target_dependencies(octree_visualizer PUBLIC
	rclcpp std_msgs visualization_msgs)