cmake_minimum_required(VERSION 3.16)
project(humanoid_ik_common)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(humanoid_ik_common INTERFACE)

target_include_directories(humanoid_ik_common INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(humanoid_ik_common INTERFACE
  Eigen3::Eigen)

install(TARGETS humanoid_ik_common
  EXPORT export_humanoid_ik_common)

install(DIRECTORY include/
  DESTINATION include)

ament_export_targets(export_humanoid_ik_common HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()
