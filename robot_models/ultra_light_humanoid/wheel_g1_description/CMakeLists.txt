cmake_minimum_required(VERSION 3.8)

project(wheel_g1_description)

find_package(ament_cmake REQUIRED)
find_package(g1_description REQUIRED)
find_package(ulh01 REQUIRED)
find_program(XACRO_EXECUTABLE xacro REQUIRED)

get_filename_component(G1_DESCRIPTION_SHARE "${g1_description_DIR}/.." ABSOLUTE)
get_filename_component(ULH01_SHARE "${ulh01_DIR}/.." ABSOLUTE)

set(GENERATED_URDF_DIR "${CMAKE_CURRENT_BINARY_DIR}/urdf")
set(GENERATED_WHEEL_G1_URDF "${GENERATED_URDF_DIR}/wheel_g1.urdf")

file(MAKE_DIRECTORY "${GENERATED_URDF_DIR}")

add_custom_command(
  OUTPUT "${GENERATED_WHEEL_G1_URDF}"
  COMMAND "${XACRO_EXECUTABLE}"
          "${CMAKE_CURRENT_SOURCE_DIR}/urdf/wheel_g1.urdf.xacro"
          -o "${GENERATED_WHEEL_G1_URDF}"
  DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/urdf/wheel_g1.urdf.xacro"
    "${CMAKE_CURRENT_SOURCE_DIR}/urdf/ulh01_unit.xacro"
  COMMENT "Generating wheel_g1.urdf from xacro"
  VERBATIM
)

add_custom_target(generate_wheel_g1_urdf ALL DEPENDS "${GENERATED_WHEEL_G1_URDF}")

install(
  DIRECTORY launch mujoco rviz urdf
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

# Expose the same model-file layout used by the current MPC launch helpers:
#   urdf/<model>.urdf for Pinocchio/RobotDescription
#   urdf/<model>.xml  for MuJoCo
install(
  FILES "${GENERATED_WHEEL_G1_URDF}"
  DESTINATION share/${PROJECT_NAME}/urdf
)
install(
  FILES mujoco/wheel_g1.xml
  DESTINATION share/${PROJECT_NAME}/urdf
)

# Keep the generated MJCF portable by installing the source-package meshes at
# the relative paths used by mujoco/wheel_g1.xml and urdf/wheel_g1.xml.
install(
  DIRECTORY "${G1_DESCRIPTION_SHARE}/meshes/"
  DESTINATION share/${PROJECT_NAME}/mujoco/assets/g1
)
install(
  DIRECTORY "${ULH01_SHARE}/meshes/"
  DESTINATION share/${PROJECT_NAME}/mujoco/assets/ulh01
)
install(
  DIRECTORY "${G1_DESCRIPTION_SHARE}/meshes/"
  DESTINATION share/${PROJECT_NAME}/urdf/assets/g1
)
install(
  DIRECTORY "${ULH01_SHARE}/meshes/"
  DESTINATION share/${PROJECT_NAME}/urdf/assets/ulh01
)

install(
  PROGRAMS
    scripts/generate_mujoco_xml.py
    scripts/run_mujoco_sim.py
    scripts/test_mujoco_kinematics.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
