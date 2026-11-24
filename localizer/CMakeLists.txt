cmake_minimum_required(VERSION 3.11)
project(localizer)

set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(localizer src/baseLocalizer.cpp src/scanMatcher.cpp)
target_include_directories(localizer PUBLIC include)
target_link_libraries(localizer PUBLIC utilities parameters voxel_key mapper)