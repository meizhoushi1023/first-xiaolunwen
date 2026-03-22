cmake_minimum_required(VERSION 3.10)
project(VRPD_RS_TW CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -Wall -Wextra")

include_directories(${CMAKE_SOURCE_DIR}/include)

add_executable(vrpd_rs_tw src/main.cpp)
