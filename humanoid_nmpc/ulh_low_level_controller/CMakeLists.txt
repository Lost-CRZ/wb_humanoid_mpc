cmake_minimum_required(VERSION 3.8)
project(ulh_low_level_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mujoco_vendor REQUIRED)
find_package(pinocchio REQUIRED)
find_package(proxsuite REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(robot_backend_interface src/interface/robotBackEndInterface.cpp)
target_compile_features(robot_backend_interface PUBLIC cxx_std_17)
target_include_directories(
  robot_backend_interface
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(
  robot_backend_interface
  rclcpp
  sensor_msgs
)
target_link_libraries(robot_backend_interface yaml-cpp::yaml-cpp)

add_library(mujoco_simulator src/mujoco_simulator/mujoco_simulator.cpp)
target_compile_features(mujoco_simulator PUBLIC cxx_std_17)
target_include_directories(
  mujoco_simulator
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(
  mujoco_simulator
  mujoco_vendor
)
target_link_libraries(
  mujoco_simulator
  robot_backend_interface
  yaml-cpp::yaml-cpp
)

add_library(visualizer_thread src/visualizer/visualizer_thread.cpp)
target_compile_features(visualizer_thread PUBLIC cxx_std_17)
target_include_directories(
  visualizer_thread
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(
  visualizer_thread
  geometry_msgs
  rclcpp
  rosgraph_msgs
  sensor_msgs
  tf2_ros
)
target_link_libraries(visualizer_thread robot_backend_interface)

add_library(two_wd_two_ws_controller src/2wd_2ws_controller/2WD2WSController.cpp)
target_compile_features(two_wd_two_ws_controller PUBLIC cxx_std_17)
target_include_directories(
  two_wd_two_ws_controller
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(
  two_wd_two_ws_controller
  PUBLIC
    pinocchio::pinocchio
    proxsuite::proxsuite
    robot_backend_interface
    yaml-cpp::yaml-cpp
)

add_library(ankle_dynamics_qp src/dynamic_qp/AnkleDynamicQP.cpp)
target_compile_features(ankle_dynamics_qp PUBLIC cxx_std_17)
target_include_directories(
  ankle_dynamics_qp
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(
  ankle_dynamics_qp
  PUBLIC
    pinocchio::pinocchio
    proxsuite::proxsuite
    robot_backend_interface
    yaml-cpp::yaml-cpp
)

add_executable(ulh_torque_margin_monitor_node src/torque_margin_monitor_node.cpp)
target_compile_features(ulh_torque_margin_monitor_node PUBLIC cxx_std_17)
ament_target_dependencies(
  ulh_torque_margin_monitor_node
  diagnostic_msgs
  rclcpp
)

install(
  TARGETS
    robot_backend_interface
    mujoco_simulator
    visualizer_thread
    ankle_dynamics_qp
    two_wd_two_ws_controller
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  INCLUDES DESTINATION include
)

install(
  TARGETS
    ulh_torque_margin_monitor_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  diagnostic_msgs
  geometry_msgs
  mujoco_vendor
  pinocchio
  proxsuite
  rclcpp
  rosgraph_msgs
  sensor_msgs
  tf2_ros
  yaml-cpp
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
