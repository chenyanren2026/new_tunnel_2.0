cmake_minimum_required(VERSION 3.16)
project(tunnel_nav_core CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(MSVC)
  add_compile_options(/O2 /W3)
else()
  add_compile_options(-O2 -Wall -Wextra -Wno-unused-parameter)
endif()

# ------------------------------------------------------------------ sources
add_library(tunnel_nav_core STATIC
  src/occupancy_map.cpp
  src/astar.cpp
  src/path.cpp
  src/timing.cpp
  src/planner.cpp
  src/tracker.cpp
  src/min_snap.cpp
)
target_include_directories(tunnel_nav_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(tunnel_nav_core PUBLIC cxx_std_17)

# the namespaced alias lets the ROS package link tunnel_nav_core::tunnel_nav_core
# both in a plain CMake build and through ament
add_library(tunnel_nav_core::tunnel_nav_core ALIAS tunnel_nav_core)

# ------------------------------------------------------------------ tools
add_executable(tunnel_nav_selftest test/test_core.cpp)
target_link_libraries(tunnel_nav_selftest PRIVATE tunnel_nav_core)

add_executable(tunnel_nav_bench bench/bench_core.cpp)
target_link_libraries(tunnel_nav_bench PRIVATE tunnel_nav_core)

add_executable(tunnel_nav_cli tools/tunnel_nav_cli.cpp)
target_link_libraries(tunnel_nav_cli PRIVATE tunnel_nav_core)

enable_testing()
add_test(NAME selftest COMMAND tunnel_nav_selftest)

# ------------------------------------------------------------------ ament / ROS 2 wrapper
find_package(ament_cmake QUIET)
if(ament_cmake_FOUND)
  ament_export_targets(tunnel_nav_coreTargets HAS_LIBRARY_TARGET)
  install(TARGETS tunnel_nav_core EXPORT tunnel_nav_coreTargets
          ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
  install(DIRECTORY include/ DESTINATION include)
  if(BUILD_TESTING)
    find_package(ament_lint_auto QUIET)
  endif()
  ament_package()
endif()
