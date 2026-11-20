project(controller)
cmake_minimum_required(VERSION 3.11)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(controller src/baseController.cpp src/dwaController.cpp)
target_include_directories(controller PUBLIC include)
target_link_libraries(controller PUBLIC utilities parameters voxel_key)