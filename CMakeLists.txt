cmake_minimum_required(VERSION 3.11)

project(Trat)

set(CMAKE_CXX_STANDARD 11)

find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${SDL2_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR}/include)

set(EXECUTABLE_SRC_PATH src/main.cpp src/rasterizer.cpp src/obj_loader.cpp)

add_executable(trat ${EXECUTABLE_SRC_PATH})