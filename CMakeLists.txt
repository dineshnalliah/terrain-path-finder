cmake_minimum_required(VERSION 3.16)
project(TerrainPlanner CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)   # turn on optimizations by default
endif()

# The planner itself, as a library that main, tests, and benchmarks all share
add_library(planner_lib src/planner.cpp)
target_include_directories(planner_lib PUBLIC include)

add_executable(planner src/main.cpp)
target_link_libraries(planner planner_lib)

# Download GoogleTest and Google Benchmark automatically
include(FetchContent)
FetchContent_Declare(googletest
  URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip)
set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
FetchContent_Declare(googlebenchmark
  URL https://github.com/google/benchmark/archive/refs/tags/v1.8.3.zip)
set(BENCHMARK_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(googletest googlebenchmark)

enable_testing()
add_executable(planner_tests tests/test_planner.cpp)
target_link_libraries(planner_tests planner_lib GTest::gtest_main)
include(GoogleTest)
gtest_discover_tests(planner_tests)

add_executable(planner_bench bench/bench_planner.cpp)
target_link_libraries(planner_bench planner_lib benchmark::benchmark)