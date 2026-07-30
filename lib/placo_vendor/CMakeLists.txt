cmake_minimum_required(VERSION 3.16)
project(placo_vendor)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Threads REQUIRED)
find_package(pinocchio REQUIRED)
find_package(eiquadprog REQUIRED)
find_package(eigenpy REQUIRED)
find_package(jsoncpp REQUIRED)

set(PLACO_BUILD_PYTHON OFF CACHE BOOL "Build PlaCo Python bindings" FORCE)

add_subdirectory(
  ${CMAKE_CURRENT_SOURCE_DIR}/../placo
  ${CMAKE_CURRENT_BINARY_DIR}/placo
)

install(
  DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../placo/src/placo
  DESTINATION include
  FILES_MATCHING
    PATTERN "*.h"
    PATTERN "*.hpp"
)

ament_export_include_directories(include)
ament_export_libraries(libplaco)
ament_export_dependencies(
  Eigen3
  Threads
  pinocchio
  eiquadprog
  eigenpy
  jsoncpp
)
ament_package()
