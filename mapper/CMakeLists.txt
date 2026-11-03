cmake_minimum_required(VERSION 3.11)
project(mapper)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(voxel_key src/VoxelKey.cpp)
target_include_directories(voxel_key PUBLIC include)
target_link_libraries(voxel_key PUBLIC utilities parameters)

add_library(tsdf_voxel src/tsdfVoxel.cpp)
target_include_directories(tsdf_voxel PUBLIC include)
target_link_libraries(tsdf_voxel PUBLIC utilities parameters voxel_key)

add_library(esdf_voxel src/esdfVoxel.cpp)
target_include_directories(esdf_voxel PUBLIC include)
target_link_libraries(esdf_voxel PUBLIC utilities parameters voxel_key)

add_library(esdf_map src/esdfMap.cpp)
target_include_directories(esdf_map PUBLIC include)
target_compile_definitions(esdf_map PRIVATE BUILD_VISUALIZER=$<BOOL:${BUILD_VISUALIZER}>)
if(BUILD_VISUALIZER)
    target_link_libraries(esdf_map PUBLIC mapping_visualizer)
endif()
target_link_libraries(esdf_map PUBLIC utilities parameters voxel_key tsdf_voxel esdf_voxel)

add_library(voxblox_map src/voxbloxMap.cpp)
target_include_directories(voxblox_map PUBLIC include)
target_link_libraries(voxblox_map PUBLIC utilities parameters cast_ray voxel_key tsdf_voxel esdf_voxel)

add_library(cast_ray src/castRay.cpp)
target_include_directories(cast_ray PUBLIC include voxel_key)
target_compile_definitions(cast_ray PUBLIC MAPPER_BACKEND=${MAPPER_BACKEND})
target_link_libraries(cast_ray PUBLIC utilities parameters voxel_key tsdf_voxel)

add_library(elevation_map src/elevationMap.cpp)
target_include_directories(elevation_map PUBLIC include)
target_link_libraries(elevation_map PUBLIC utilities parameters)

add_library(octree src/octree.cpp)
target_compile_definitions(octree PRIVATE BUILD_VISUALIZER=$<BOOL:${BUILD_VISUALIZER}>)
if(BUILD_VISUALIZER)
    target_link_libraries(octree PUBLIC mapping_visualizer)
endif()
target_include_directories(octree PRIVATE include voxel_key)
target_link_libraries(octree PUBLIC utilities parameters voxel_key elevation_map)

if(MAPPER_BACKEND STREQUAL "1")
    add_library(mapper src/baseMapper.cpp src/voxbloxMap.cpp src/tsdfMap.cpp)
    target_link_libraries(mapper PUBLIC esdf_map)
else()
    add_library(mapper src/baseMapper.cpp src/occupancyMap.cpp)
endif()
target_compile_definitions(mapper PUBLIC MAPPER_BACKEND=${MAPPER_BACKEND})
target_include_directories(mapper PRIVATE include cast_ray octree voxel_key)
target_link_libraries(mapper PUBLIC utilities parameters cast_ray octree)
target_compile_definitions(mapper PUBLIC BUILD_VISUALIZER=$<BOOL:${BUILD_VISUALIZER}>)
if(BUILD_VISUALIZER)
    target_link_libraries(mapper PUBLIC mapping_visualizer)
endif()

include(CTest)

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(voxel_key_tests tests/voxel_key_tests.cpp src/VoxelKey.cpp)
target_include_directories(voxel_key_tests PRIVATE
    include
    ../utilities/include
    ../parameters/include)
if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(voxel_key_tests PRIVATE
        utilities Eigen3::Eigen yaml-cpp::yaml-cpp)
else()
    target_link_libraries(voxel_key_tests PRIVATE utilities Eigen3::Eigen yaml-cpp)
endif()

foreach(test_case constructors conversion boundaries centers round_trip)
    add_test(NAME voxel_key_${test_case} COMMAND voxel_key_tests ${test_case})
endforeach()



add_executable(cast_ray_tests
    tests/cast_ray_tests.cpp src/castRay.cpp src/VoxelKey.cpp)
target_include_directories(cast_ray_tests PRIVATE
    include ../utilities/include ../parameters/include)
if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(cast_ray_tests PRIVATE
        utilities Eigen3::Eigen yaml-cpp::yaml-cpp)
else()
    target_link_libraries(cast_ray_tests PRIVATE utilities Eigen3::Eigen yaml-cpp)
endif()
foreach(test_case positive_x positive_y positive_z negative_x negative_y negative_z
                    same_voxel zero_length boundary_start oblique negative_boundary negative_oblique)
    add_test(NAME cast_ray_${test_case} COMMAND cast_ray_tests ${test_case})
    set_tests_properties(cast_ray_${test_case} PROPERTIES TIMEOUT 1)
endforeach()

add_executable(octree_tests
    tests/octree_tests.cpp src/octree.cpp src/VoxelKey.cpp)
target_include_directories(octree_tests PRIVATE
    include ../utilities/include ../parameters/include)
if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(octree_tests PRIVATE
        utilities Eigen3::Eigen yaml-cpp::yaml-cpp)
else()
    target_link_libraries(octree_tests PRIVATE utilities Eigen3::Eigen yaml-cpp)
endif()

foreach(test_case empty neighbors octants ancestors free_children)
    add_test(NAME octree_${test_case}
                COMMAND octree_tests ${test_case})
    set_tests_properties(octree_${test_case} PROPERTIES TIMEOUT 5)
endforeach()

option(BUILD_OCTOMAP_BENCHMARK "Build comparison with OctoMap" OFF)
if(BUILD_OCTOMAP_BENCHMARK)
    find_package(octomap REQUIRED CONFIG)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(nav_msgs REQUIRED)
    add_executable(octomap_live_benchmark benchmarks/octomap_live_benchmark.cpp)
    target_include_directories(octomap_live_benchmark PRIVATE
        include ${OCTOMAP_INCLUDE_DIRS})
    target_link_libraries(octomap_live_benchmark PRIVATE
        octree cast_ray voxel_key utilities parameters ${OCTOMAP_LIBRARIES})
    ament_target_dependencies(octomap_live_benchmark PUBLIC rclcpp sensor_msgs nav_msgs)
    add_executable(octomap_benchmark benchmarks/octomap_benchmark.cpp)
    target_include_directories(octomap_benchmark PRIVATE
        include ${OCTOMAP_INCLUDE_DIRS})
    target_link_libraries(octomap_benchmark PRIVATE
        mapper octree voxel_key ${OCTOMAP_LIBRARIES})
endif()

add_executable(elevation_map_tests tests/elevation_map_tests.cpp src/elevationMap.cpp)
target_include_directories(elevation_map_tests PRIVATE
    include ../utilities/include ../parameters/include)
if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(elevation_map_tests PRIVATE utilities Eigen3::Eigen yaml-cpp::yaml-cpp)
else()
    target_link_libraries(elevation_map_tests PRIVATE utilities Eigen3::Eigen yaml-cpp)
endif()
add_test(NAME elevation_map_surface_snapshot COMMAND elevation_map_tests)

# Isolate TSDF traversal from runtime YAML and ROS configuration.
add_executable(tsdf_ray_tests tests/tsdf_ray_tests.cpp
    src/castRay.cpp src/VoxelKey.cpp src/tsdfVoxel.cpp)
target_include_directories(tsdf_ray_tests PRIVATE
    include ../utilities/include ../parameters/include)
target_compile_definitions(tsdf_ray_tests PRIVATE MAPPER_BACKEND=1)
if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(tsdf_ray_tests PRIVATE utilities Eigen3::Eigen yaml-cpp::yaml-cpp)
else()
    target_link_libraries(tsdf_ray_tests PRIVATE utilities Eigen3::Eigen yaml-cpp)
endif()
add_test(NAME tsdf_ray_surface_band COMMAND tsdf_ray_tests)
set_tests_properties(tsdf_ray_surface_band PROPERTIES TIMEOUT 2)

# Exercise queue termination without starting ROS marker publishers.
add_executable(esdf_propagation_tests tests/esdf_propagation_tests.cpp
    src/esdfMap.cpp src/baseMapper.cpp)
target_compile_definitions(esdf_propagation_tests PRIVATE BUILD_VISUALIZER=0)
target_link_libraries(esdf_propagation_tests PRIVATE esdf_voxel tsdf_voxel cast_ray parameters)
add_test(NAME esdf_queue_termination COMMAND esdf_propagation_tests)
set_tests_properties(esdf_queue_termination PROPERTIES TIMEOUT 5)
