cmake_minimum_required(VERSION 3.16)
project(full_ik_solver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(humanoid_ik_common REQUIRED)
find_package(placo_arm_ik REQUIRED)
find_package(placo_leg_ik REQUIRED)
find_package(placo_vendor REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

set(full_ik_solver_core_sources
  src/arm/arm_ik_group.cpp
  src/arm/arm_ik_worker.cpp
  src/config/full_ik_config_loader.cpp
  src/leg/leg_posture_solver.cpp
  src/posture/posture_target_manager.cpp
  src/full_ik_solver.cpp
  src/input/pico_button_receiver.cpp
  src/support/support_polygon_filter.cpp
  src/threading/full_ik_thread_manager.cpp
  src/visualization/full_ik_visualizer.cpp)

add_library(full_ik_solver_core
  ${full_ik_solver_core_sources})

target_include_directories(full_ik_solver_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_include_directories(full_ik_solver_core PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../placo_arm_ik/include
  ${CMAKE_CURRENT_SOURCE_DIR}/../placo_leg_ik/include)

add_executable(full_ik_solver_node
  src/full_ik_solver_node.cpp)

target_include_directories(full_ik_solver_node PRIVATE
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/../placo_arm_ik/include
  ${CMAKE_CURRENT_SOURCE_DIR}/../placo_leg_ik/include)

target_compile_definitions(full_ik_solver_core PUBLIC
  BOOST_FUSION_INVOKE_MAX_ARITY=12
  BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
  BOOST_MPL_LIMIT_LIST_SIZE=30
  BOOST_MPL_LIMIT_VECTOR_SIZE=30)

target_compile_definitions(full_ik_solver_node PRIVATE
  BOOST_FUSION_INVOKE_MAX_ARITY=12
  BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
  BOOST_MPL_LIMIT_LIST_SIZE=30
  BOOST_MPL_LIMIT_VECTOR_SIZE=30)

if(EXISTS "/opt/ros/jazzy/include/pinocchio/deprecated")
  target_include_directories(full_ik_solver_core PUBLIC
    /opt/ros/jazzy/include/pinocchio/deprecated)
  target_include_directories(full_ik_solver_node PRIVATE
    /opt/ros/jazzy/include/pinocchio/deprecated)
endif()

find_library(PLACO_ARM_IK_SOLVER_LIB
  NAMES placo_arm_ik_solver
  PATHS "${placo_arm_ik_DIR}/../../../lib"
  NO_DEFAULT_PATH)

if(NOT PLACO_ARM_IK_SOLVER_LIB)
  message(FATAL_ERROR "Could not find placo_arm_ik_solver library")
endif()

find_library(PLACO_LEG_IK_SOLVER_LIB
  NAMES placo_leg_ik_solver
  PATHS "${placo_leg_ik_DIR}/../../../lib"
  NO_DEFAULT_PATH)

if(NOT PLACO_LEG_IK_SOLVER_LIB)
  message(FATAL_ERROR "Could not find placo_leg_ik_solver library")
endif()

ament_target_dependencies(full_ik_solver_core
  ament_index_cpp
  geometry_msgs
  humanoid_ik_common
  placo_arm_ik
  placo_leg_ik
  placo_vendor
  rcl_interfaces
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_eigen
  tf2_ros
  visualization_msgs)

target_link_libraries(full_ik_solver_core
  Eigen3::Eigen
  ${PLACO_ARM_IK_SOLVER_LIB}
  ${PLACO_LEG_IK_SOLVER_LIB})

ament_target_dependencies(full_ik_solver_node
  rclcpp)

target_link_libraries(full_ik_solver_node
  full_ik_solver_core)

install(TARGETS full_ik_solver_core
  EXPORT export_full_ik_solver_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS full_ik_solver_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY config docs launch rviz
  DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(full_ik_solver_core)
ament_export_targets(export_full_ik_solver_core HAS_LIBRARY_TARGET)
ament_export_dependencies(
  ament_index_cpp
  geometry_msgs
  humanoid_ik_common
  placo_arm_ik
  placo_leg_ik
  placo_vendor
  rcl_interfaces
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_eigen
  tf2_ros
  visualization_msgs)

ament_package()
