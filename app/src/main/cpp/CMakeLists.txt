cmake_minimum_required(VERSION 3.22)
project(pixelpoint CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(pixelpoint SHARED
    native.cpp
    core/bus.cpp
    core/cpu.cpp
    core/cartridge.cpp
    core/bios_hle.cpp)
target_include_directories(pixelpoint PRIVATE core)
target_compile_options(pixelpoint PRIVATE -O2)
target_link_libraries(pixelpoint log)
