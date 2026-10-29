cmake_minimum_required(VERSION 3.11)
project(parameters)

set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} src/parameters.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(${PROJECT_NAME} PUBLIC yaml-cpp::yaml-cpp utilities)

# Resolve the workspace config at build time, independently of the launch directory.
target_compile_definitions(${PROJECT_NAME} PRIVATE
    COMM_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/../config/comm.yaml"
    MAPPER_BACKEND="${MAPPER_BACKEND}")
