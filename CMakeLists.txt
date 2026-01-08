cmake_minimum_required(VERSION 3.31)
project(lulz)

set(CMAKE_CXX_STANDARD 23)

enable_testing()

add_executable(lulz main.cpp)

add_subdirectory(test)
