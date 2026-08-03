cmake_minimum_required(VERSION 3.16)
project(ik_wb_mpc)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED COMPONENTS
  system
  filesystem
  log
  log_setup)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(full_ik_solver REQUIRED)
find_package(humanoid_common_mpc REQUIRED)
find_package(humanoid_wb_mpc REQUIRED)
find_package(ocs2_core REQUIRED)
find_package(ocs2_oc REQUIRED)
find_package(placo_arm_ik REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME}
  src/BufferedIkWbMpcReferenceManager.cpp
  src/FullIkBufferedReference.cpp
  src/IkWbMpcReferenceManager.cpp
  src/PlacoWholeBodyIkReference.cpp)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(${PROJECT_NAME}
  Boost
  full_ik_solver
  geometry_msgs
  humanoid_common_mpc
  humanoid_wb_mpc
  ocs2_core
  ocs2_oc
  placo_arm_ik
  rclcpp
  tf2
  tf2_ros)

target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  full_ik_solver::full_ik_solver_core
  placo_arm_ik::placo_arm_ik_solver)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Boost
  full_ik_solver
  geometry_msgs
  humanoid_common_mpc
  humanoid_wb_mpc
  ocs2_core
  ocs2_oc
  placo_arm_ik
  rclcpp
  tf2
  tf2_ros)
ament_package()
