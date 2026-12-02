cmake_minimum_required(VERSION 3.20)

project(
  uav_path_planner
  VERSION 1.0.0
  DESCRIPTION "UAV Path Planning & Threat-Avoidance Engine (A* / Dijkstra / Weighted A*)"
  LANGUAGES CXX
)

option(UAV_PLANNER_BUILD_TESTS "Build GoogleTest unit test suite" ON)
option(UAV_PLANNER_STRICT_WARNINGS "Enable strict compiler warnings" ON)
option(UAV_PLANNER_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)
option(UAV_PLANNER_ENABLE_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

# Reusable interface target for consistent C++20 and compiler flags
add_library(uav_planner_compiler_options INTERFACE)
target_compile_features(uav_planner_compiler_options INTERFACE cxx_std_20)

if(UAV_PLANNER_STRICT_WARNINGS)
  if(MSVC)
    target_compile_options(uav_planner_compiler_options INTERFACE /W4 /permissive-)
    if(UAV_PLANNER_WARNINGS_AS_ERRORS)
      target_compile_options(uav_planner_compiler_options INTERFACE /WX)
    endif()
  else()
    target_compile_options(
      uav_planner_compiler_options
      INTERFACE
        -Wall
        -Wextra
        -Wpedantic
        -Wconversion
        -Wsign-conversion
        -Wshadow
        -Wnon-virtual-dtor
    )
    if(UAV_PLANNER_WARNINGS_AS_ERRORS)
      target_compile_options(uav_planner_compiler_options INTERFACE -Werror)
    endif()
  endif()
endif()

if(UAV_PLANNER_ENABLE_SANITIZERS AND NOT MSVC)
  target_compile_options(
    uav_planner_compiler_options
    INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer
  )
  target_link_options(
    uav_planner_compiler_options
    INTERFACE -fsanitize=address,undefined
  )
endif()

# Core zero-dependency C++20 STL library
add_library(uav_planner_core STATIC
  src/version.cpp
  src/core/threat_source.cpp
  src/core/grid_map.cpp
  src/core/cost_model.cpp
  src/algorithms/heuristics.cpp
  src/algorithms/path_planner.cpp
  src/algorithms/astar_planner.cpp
  src/algorithms/dijkstra_planner.cpp
  src/algorithms/path_smoother.cpp
  src/algorithms/mission_planner.cpp
  src/sim/mission_simulator.cpp
  src/io/mini_json.cpp
  src/io/scenario_loader.cpp
  src/io/terminal_visualizer.cpp
  src/io/svg_exporter.cpp
  src/io/json_exporter.cpp
  src/app/engine_rpc.cpp
)
add_library(uav_planner::core ALIAS uav_planner_core)

set_target_properties(
  uav_planner_core
  PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)

target_include_directories(
  uav_planner_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(uav_planner_core PRIVATE uav_planner_compiler_options)

# CLI executable
add_executable(uav_planner_cli src/main.cpp)
set_target_properties(
  uav_planner_cli
  PROPERTIES
    CXX_STANDARD 20
    CXX_STANDARD_REQUIRED ON
    CXX_EXTENSIONS OFF
)
target_link_libraries(
  uav_planner_cli
  PRIVATE
    uav_planner::core
    uav_planner_compiler_options
)

if(UAV_PLANNER_BUILD_TESTS)
  enable_testing()
  include(FetchContent)
  FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.15.2
  )
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  include(GoogleTest)

  add_executable(uav_planner_tests
    tests/test_grid_map.cpp
    tests/test_heuristics_cost.cpp
    tests/test_planners.cpp
    tests/test_mission_smoother.cpp
    tests/test_scenario_io.cpp
    tests/test_simulation.cpp
    tests/test_engine_rpc.cpp
  )
  set_target_properties(
    uav_planner_tests
    PROPERTIES
      CXX_STANDARD 20
      CXX_STANDARD_REQUIRED ON
      CXX_EXTENSIONS OFF
  )
  target_link_libraries(
    uav_planner_tests
    PRIVATE
      uav_planner::core
      uav_planner_compiler_options
      GTest::gtest_main
  )
  gtest_discover_tests(uav_planner_tests DISCOVERY_TIMEOUT 30)
endif()

# Native install & CPack distribution configuration
include(GNUInstallDirs)
install(TARGETS uav_planner_cli RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY scenarios DESTINATION ${CMAKE_INSTALL_DATADIR}/uav_path_planner)

set(CPACK_PACKAGE_NAME "UAVPathPlannerEngine")
set(CPACK_PACKAGE_VENDOR "Balcayy-ai")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY
    "C++20 UAV Path Planning & Threat-Avoidance Engine (A* / Dijkstra / Dynamic Simulator)")
set(CPACK_PACKAGE_VERSION_MAJOR ${PROJECT_VERSION_MAJOR})
set(CPACK_PACKAGE_VERSION_MINOR ${PROJECT_VERSION_MINOR})
set(CPACK_PACKAGE_VERSION_PATCH ${PROJECT_VERSION_PATCH})
set(CPACK_RESOURCE_FILE_LICENSE "${CMAKE_CURRENT_SOURCE_DIR}/LICENSE")
if(WIN32)
  set(CPACK_GENERATOR "ZIP;NSIS")
elseif(APPLE)
  set(CPACK_GENERATOR "TGZ;ZIP")
else()
  set(CPACK_GENERATOR "TGZ")
endif()
include(CPack)
