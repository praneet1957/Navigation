cmake_minimum_required(VERSION 3.11)
project(planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(planner src/aStar.cpp src/dStar.cpp)
target_include_directories(planner PUBLIC include)
target_link_libraries(planner PUBLIC utilities parameters voxel_key)
target_compile_definitions(planner PUBLIC BUILD_VISUALIZER=$<BOOL:${BUILD_VISUALIZER}>)
if(BUILD_VISUALIZER)
    target_link_libraries(planner PUBLIC mapping_visualizer)
endif()
