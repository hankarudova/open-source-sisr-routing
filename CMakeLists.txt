cmake_minimum_required(VERSION 3.10)

project(VRP)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED True)

# Profiler
#set(CMAKE_CXX_FLAGS "-g -gdwarf-2")

# MSVC: build with --config Release; its default flags (/EHsc, /O2) must stay
if(NOT MSVC)
    set(CMAKE_CXX_FLAGS "-O3")
    set(CMAKE_CXX_COMPILER g++)
endif()

# Logging and debugging flags
#add_definitions(-DLOG_DEBUG)
#add_definitions(-DLOG_INFO)
add_definitions(-DLOG_BUG)
#add_definitions(-DLOG_TIMING)
#add_definitions(-DVALIDATION_ENABLED)

file(GLOB_RECURSE SOURCES "src/*.cpp" "lib/*.cpp" "lib/*.hpp")

add_executable(solver ${SOURCES})
target_include_directories(solver PRIVATE ${CMAKE_SOURCE_DIR}/src ${CMAKE_SOURCE_DIR})
