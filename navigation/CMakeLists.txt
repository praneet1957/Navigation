cmake_minimum_required(VERSION 3.11)
project(navigation)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(navigation src/navigator.cpp)
target_include_directories(navigation PUBLIC include ../mapper/include)
target_compile_definitions(navigation PUBLIC MAPPER_BACKEND=${MAPPER_BACKEND})
target_link_libraries(navigation PUBLIC
	utilities parameters comm mapper planner controller estimator localizer)