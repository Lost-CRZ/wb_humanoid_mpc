cmake_minimum_required(VERSION 3.16)
project(placo_arm_ik)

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
find_package(interactive_markers REQUIRED)
find_package(placo_vendor REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(placo_arm_ik_solver STATIC
  src/placo_arm_ik_solver.cpp)

target_include_directories(placo_arm_ik_solver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_definitions(placo_arm_ik_solver PRIVATE
  BOOST_FUSION_INVOKE_MAX_ARITY=12
  BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
  BOOST_MPL_LIMIT_LIST_SIZE=30
  BOOST_MPL_LIMIT_VECTOR_SIZE=30)

if(EXISTS "/opt/ros/jazzy/include/pinocchio/deprecated")
  target_include_directories(placo_arm_ik_solver PRIVATE
    /opt/ros/jazzy/include/pinocchio/deprecated)
endif()

ament_target_dependencies(placo_arm_ik_solver
  placo_vendor)

target_link_libraries(placo_arm_ik_solver
  Eigen3::Eigen)

add_executable(placo_arm_ik_node
  src/placo_arm_ik_config_loader.cpp
  src/placo_arm_ik_node.cpp)

target_include_directories(placo_arm_ik_node PRIVATE
  include)

ament_target_dependencies(placo_arm_ik_node
  ament_index_cpp
  geometry_msgs
  humanoid_ik_common
  interactive_markers
  rcl_interfaces
  rclcpp
  sensor_msgs
  tf2
  tf2_eigen
  tf2_ros
  visualization_msgs)

target_link_libraries(placo_arm_ik_node
  placo_arm_ik_solver)

install(TARGETS placo_arm_ik_solver
  EXPORT export_placo_arm_ik_solver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(TARGETS placo_arm_ik_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

ament_export_targets(export_placo_arm_ik_solver HAS_LIBRARY_TARGET)
ament_export_dependencies(humanoid_ik_common placo_vendor rcl_interfaces rclcpp)
ament_package()
