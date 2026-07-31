cmake_minimum_required(VERSION 3.16)
project(lower_posture_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(placo_vendor REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(lower_posture_controller_core STATIC
  src/lower_posture_controller.cpp)

target_include_directories(lower_posture_controller_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_compile_definitions(lower_posture_controller_core PRIVATE
  BOOST_FUSION_INVOKE_MAX_ARITY=12
  BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
  BOOST_MPL_LIMIT_LIST_SIZE=30
  BOOST_MPL_LIMIT_VECTOR_SIZE=30)

if(EXISTS "/opt/ros/jazzy/include/pinocchio/deprecated")
  target_include_directories(lower_posture_controller_core PRIVATE
    /opt/ros/jazzy/include/pinocchio/deprecated)
endif()

ament_target_dependencies(lower_posture_controller_core
  placo_vendor)

target_link_libraries(lower_posture_controller_core
  Eigen3::Eigen)

add_executable(lower_posture_controller_node
  src/lower_posture_controller_node.cpp)

target_include_directories(lower_posture_controller_node PRIVATE
  include)

ament_target_dependencies(lower_posture_controller_node
  ament_index_cpp
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
  tf2
  tf2_eigen
  tf2_ros
  visualization_msgs)

target_link_libraries(lower_posture_controller_node
  lower_posture_controller_core)

install(TARGETS lower_posture_controller_core
  EXPORT export_lower_posture_controller_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(TARGETS lower_posture_controller_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

ament_export_targets(export_lower_posture_controller_core HAS_LIBRARY_TARGET)
ament_export_dependencies(placo_vendor)
ament_package()
