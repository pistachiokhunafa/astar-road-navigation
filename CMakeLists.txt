cmake_minimum_required(VERSION 3.16)
project(astar_road_navigation CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")
add_compile_options(-Wall -Wextra -Wpedantic)

add_library(nav src/graph.cpp src/search.cpp)
target_include_directories(nav PUBLIC include)

add_executable(route src/route.cpp)
target_link_libraries(route nav)

add_executable(bench src/bench.cpp)
target_link_libraries(bench nav)

add_executable(tests tests/test_search.cpp)
target_link_libraries(tests nav)

enable_testing()
add_test(NAME synthetic COMMAND tests)
