project(estimator)
cmake_minimum_required(VERSION 3.11)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(estimator src/baseEstimator.cpp src/EKF.cpp)
target_link_libraries(estimator PUBLIC utilities parameters)
target_include_directories(estimator PUBLIC include)

