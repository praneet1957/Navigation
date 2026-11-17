cmake_minimum_required(VERSION 3.11)
project(robot_mapping)

option(BUILD_VISUALIZER "Build ROS marker visualization" ON)

set(MAPPER_BACKEND "0" CACHE STRING "Mapper backend: 0=occupancy, 1=TSDF")
set_property(CACHE MAPPER_BACKEND PROPERTY STRINGS 0 1)
if(NOT MAPPER_BACKEND STREQUAL "0" AND NOT MAPPER_BACKEND STREQUAL "1")
    message(FATAL_ERROR "MAPPER_BACKEND must be 0 (occupancy) or 1 (TSDF)")
endif()
message(STATUS "Mapper backend: ${MAPPER_BACKEND}")

add_subdirectory(utilities)
add_subdirectory(parameters)
add_subdirectory(comm)
if(BUILD_VISUALIZER)
    add_subdirectory(visualizer)
endif()
add_subdirectory(mapper)
add_subdirectory(planner)
add_subdirectory(navigation)

add_executable(robot_mapping main.cpp)
target_include_directories(robot_mapping PRIVATE include)
target_link_libraries(robot_mapping PRIVATE
	utilities parameters comm mapper navigation)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
	add_compile_options(-g -fno-omit-frame-pointer)
else()
	message(FATAL_ERROR "Profiling flags require GCC or Clang")
endif()
