cmake_minimum_required(VERSION 3.11)
project(robot_mapping)

set(MAPPER_BACKEND 0)
if(MAPPER_BACKEND STREQUAL "TSDF_ESDF")
	set(MAPPER_BACKEND 1)
endif()
message(STATUS "Mapper backend: ${MAPPER_BACKEND}")

add_subdirectory(utilities)
add_subdirectory(parameters)
add_subdirectory(comm)
add_subdirectory(mapper)
add_subdirectory(navigation)
add_subdirectory(visualizer)

add_executable(robot_mapping main.cpp)
target_include_directories(robot_mapping PRIVATE include)
target_link_libraries(robot_mapping PRIVATE
	utilities parameters comm mapper navigation octree_visualizer)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
	add_compile_options(-g -fno-omit-frame-pointer)
else()
	message(FATAL_ERROR "Profiling flags require GCC or Clang")
endif()
