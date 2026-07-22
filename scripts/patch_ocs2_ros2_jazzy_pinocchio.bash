#!/usr/bin/env bash
#
# Apply local ROS Jazzy / Pinocchio compatibility patches to lib/ocs2_ros2.
# This is useful because lib/ocs2_ros2 is a nested git repository, so the
# top-level wb_humanoid_mpc repository only records "modified content".

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
OCS2_DIR="${REPO_ROOT}/lib/ocs2_ros2"

if [ ! -d "${OCS2_DIR}/.git" ] && ! git -C "${OCS2_DIR}" rev-parse --git-dir >/dev/null 2>&1; then
  echo "error: ${OCS2_DIR} is not a git working tree" >&2
  exit 1
fi

PATCH_FILE="$(mktemp)"
cleanup() {
  rm -f "${PATCH_FILE}"
}
trap cleanup EXIT

cat >"${PATCH_FILE}" <<'PATCH'
diff --git a/ocs2_pinocchio/ocs2_centroidal_model/src/CentroidalModelRbdConversions.cpp b/ocs2_pinocchio/ocs2_centroidal_model/src/CentroidalModelRbdConversions.cpp
index 2d99c9789..0a4e31b5c 100644
--- a/ocs2_pinocchio/ocs2_centroidal_model/src/CentroidalModelRbdConversions.cpp
+++ b/ocs2_pinocchio/ocs2_centroidal_model/src/CentroidalModelRbdConversions.cpp
@@ -189,7 +189,7 @@ vector_t CentroidalModelRbdConversions::computeRbdTorqueFromCentroidalModelPD(co
   pinocchio::container::aligned_vector<pinocchio::Force> fextDesired(model.njoints, pinocchio::Force::Zero());
   for (size_t i = 0; i < info.numThreeDofContacts; i++) {
     const auto frameIndex = info.endEffectorFrameIndices[i];
-    const auto jointIndex = model.frames[frameIndex].parent;
+    const auto jointIndex = model.frames[frameIndex].parentJoint;
     const Vector3 translationJointFrameToContactFrame = model.frames[frameIndex].placement.translation();
     const Matrix3 rotationWorldFrameToJointFrame = data.oMi[jointIndex].rotation().transpose();
     const Vector3 contactForce = rotationWorldFrameToJointFrame * centroidal_model::getContactForces(desiredInput, i, info);
@@ -198,7 +198,7 @@ vector_t CentroidalModelRbdConversions::computeRbdTorqueFromCentroidalModelPD(co
   }
   for (size_t i = info.numThreeDofContacts; i < info.numThreeDofContacts + info.numSixDofContacts; i++) {
     const auto frameIndex = info.endEffectorFrameIndices[i];
-    const auto jointIndex = model.frames[frameIndex].parent;
+    const auto jointIndex = model.frames[frameIndex].parentJoint;
     const Vector3 translationJointFrameToContactFrame = model.frames[frameIndex].placement.translation();
     const Matrix3 rotationWorldFrameToJointFrame = data.oMi[jointIndex].rotation().transpose();
     const Vector3 contactForce = rotationWorldFrameToJointFrame * centroidal_model::getContactForces(desiredInput, i, info);
diff --git a/ocs2_pinocchio/ocs2_pinocchio_interface/CMakeLists.txt b/ocs2_pinocchio/ocs2_pinocchio_interface/CMakeLists.txt
index b333df4e2..af307f160 100644
--- a/ocs2_pinocchio/ocs2_pinocchio_interface/CMakeLists.txt
+++ b/ocs2_pinocchio/ocs2_pinocchio_interface/CMakeLists.txt
@@ -27,6 +27,7 @@ find_package(urdfdom REQUIRED)
 find_package(Boost REQUIRED COMPONENTS
   system
   filesystem
+  serialization
   log
   log_setup
 )
@@ -65,6 +66,7 @@ add_library(${PROJECT_NAME}
 target_include_directories(${PROJECT_NAME} PUBLIC
   $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
   $<INSTALL_INTERFACE:include>
+  ${pinocchio_INCLUDE_DIRS}
 )
 
 ament_target_dependencies(${PROJECT_NAME}
@@ -77,7 +79,7 @@ ament_target_dependencies(${PROJECT_NAME}
 )
 
 target_link_libraries(${PROJECT_NAME}
-  ${pinocchio_LIBRARIES}
+  pinocchio::pinocchio
 )
 
 target_compile_options(${PROJECT_NAME} PUBLIC ${OCS2_PINOCCHIO_FLAGS})
@@ -122,6 +124,7 @@ ament_export_dependencies(ocs2_core)
 ament_export_dependencies(ocs2_robotic_tools)
 ament_export_dependencies(urdf)
 ament_export_dependencies(urdfdom)
+ament_export_dependencies(pinocchio)
 
 ############
 # Testing ##
diff --git a/ocs2_pinocchio/ocs2_pinocchio_interface/src/PinocchioInterface.cpp b/ocs2_pinocchio/ocs2_pinocchio_interface/src/PinocchioInterface.cpp
index 4a9e441da..56c593853 100644
--- a/ocs2_pinocchio/ocs2_pinocchio_interface/src/PinocchioInterface.cpp
+++ b/ocs2_pinocchio/ocs2_pinocchio_interface/src/PinocchioInterface.cpp
@@ -75,7 +75,7 @@ std::ostream& operator<<(std::ostream& os, const PinocchioInterface& p) {
   for (int k = 0; k < model.nframes; ++k) {
     os << std::setw(20) << model.frames[k].name << ":  ";
     os << " ID = " << k;
-    os << ", parent = " << model.frames[k].parent;
+    os << ", parentJoint = " << model.frames[k].parentJoint;
     os << ", type = ";
 
     std::string frameType;
diff --git a/ocs2_pinocchio/ocs2_self_collision/CMakeLists.txt b/ocs2_pinocchio/ocs2_self_collision/CMakeLists.txt
index 5f695dad3..f1c78a7db 100644
--- a/ocs2_pinocchio/ocs2_self_collision/CMakeLists.txt
+++ b/ocs2_pinocchio/ocs2_self_collision/CMakeLists.txt
@@ -24,6 +24,9 @@ find_package(Boost REQUIRED COMPONENTS
 )
 
 find_package(pinocchio REQUIRED)
+if(TARGET pinocchio::pinocchio)
+  set(pinocchio_LIBRARIES pinocchio::pinocchio)
+endif()
 find_package(hpp-fcl  REQUIRED)
 
 # requires liboctomap-dev and libassimp-dev
diff --git a/ocs2_pinocchio/ocs2_self_collision_visualization/CMakeLists.txt b/ocs2_pinocchio/ocs2_self_collision_visualization/CMakeLists.txt
index 0cff18706..6c5a50ec8 100644
--- a/ocs2_pinocchio/ocs2_self_collision_visualization/CMakeLists.txt
+++ b/ocs2_pinocchio/ocs2_self_collision_visualization/CMakeLists.txt
@@ -22,8 +22,10 @@ find_package(catkin REQUIRED COMPONENTS
   ${CATKIN_PACKAGE_DEPENDENCIES}
 )
 
-find_package(PkgConfig REQUIRED)
-pkg_check_modules(pinocchio REQUIRED pinocchio)
+find_package(pinocchio REQUIRED)
+if(TARGET pinocchio::pinocchio)
+  set(pinocchio_LIBRARIES pinocchio::pinocchio)
+endif()
 pkg_check_modules(hpp-fcl REQUIRED hpp-fcl)
 # requires liboctomap-dev and libassimp-dev
 
diff --git a/ocs2_pinocchio/ocs2_sphere_approximation/CMakeLists.txt b/ocs2_pinocchio/ocs2_sphere_approximation/CMakeLists.txt
index 3de2d158f..071666e4b 100644
--- a/ocs2_pinocchio/ocs2_sphere_approximation/CMakeLists.txt
+++ b/ocs2_pinocchio/ocs2_sphere_approximation/CMakeLists.txt
@@ -15,8 +15,10 @@ find_package(catkin REQUIRED COMPONENTS
   ${CATKIN_PACKAGE_DEPENDENCIES}
 )
 
-find_package(PkgConfig REQUIRED)
-pkg_check_modules(pinocchio REQUIRED pinocchio)
+find_package(pinocchio REQUIRED)
+if(TARGET pinocchio::pinocchio)
+  set(pinocchio_LIBRARIES pinocchio::pinocchio)
+endif()
 
 find_package(Eigen3 3.3 REQUIRED NO_MODULE)
 
diff --git a/ocs2_robotic_examples/ocs2_legged_robot/CMakeLists.txt b/ocs2_robotic_examples/ocs2_legged_robot/CMakeLists.txt
index 91441ae25..a23fc5174 100644
--- a/ocs2_robotic_examples/ocs2_legged_robot/CMakeLists.txt
+++ b/ocs2_robotic_examples/ocs2_legged_robot/CMakeLists.txt
@@ -43,6 +43,9 @@ find_package(Eigen3 3.3 REQUIRED NO_MODULE)
 set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -fopenmp -std=c++11 -Wfatal-errors")
 
 find_package(pinocchio REQUIRED)
+if(TARGET pinocchio::pinocchio)
+  set(pinocchio_LIBRARIES pinocchio::pinocchio)
+endif()
 
 ###########
 ## Build ##
diff --git a/ocs2_robotic_examples/ocs2_legged_robot_ros/CMakeLists.txt b/ocs2_robotic_examples/ocs2_legged_robot_ros/CMakeLists.txt
index da8e1cbfd..bac131714 100644
--- a/ocs2_robotic_examples/ocs2_legged_robot_ros/CMakeLists.txt
+++ b/ocs2_robotic_examples/ocs2_legged_robot_ros/CMakeLists.txt
@@ -20,6 +20,9 @@ find_package(ocs2_ros2_msgs REQUIRED)
 find_package(ocs2_ros2_interfaces REQUIRED)
 find_package(ocs2_legged_robot REQUIRED)
 find_package(pinocchio REQUIRED)
+if(TARGET pinocchio::pinocchio)
+  set(pinocchio_LIBRARIES pinocchio::pinocchio)
+endif()
 find_package(sensor_msgs REQUIRED)
 
 find_package(Boost REQUIRED COMPONENTS
@@ -31,9 +34,6 @@ find_package(Boost REQUIRED COMPONENTS
 
 find_package(Eigen3 3.3 REQUIRED NO_MODULE)
 
-find_package(PkgConfig REQUIRED)
-pkg_check_modules(pinocchio REQUIRED pinocchio)
-
 ###################################
 ## catkin specific configuration ##
 ###################################
diff --git a/ocs2_robotic_examples/ocs2_mobile_manipulator/CMakeLists.txt b/ocs2_robotic_examples/ocs2_mobile_manipulator/CMakeLists.txt
index 9d010712d..c5db21fa3 100644
--- a/ocs2_robotic_examples/ocs2_mobile_manipulator/CMakeLists.txt
+++ b/ocs2_robotic_examples/ocs2_mobile_manipulator/CMakeLists.txt
@@ -23,8 +23,10 @@ find_package(Boost REQUIRED COMPONENTS
   filesystem
 )
 
-find_package(PkgConfig REQUIRED)
-pkg_check_modules(pinocchio REQUIRED pinocchio)
+find_package(pinocchio REQUIRED)
+if(TARGET pinocchio::pinocchio)
+  set(pinocchio_LIBRARIES pinocchio::pinocchio)
+endif()
 
 find_package(Eigen3 3.3 REQUIRED NO_MODULE)
 
diff --git a/ocs2_robotic_examples/ocs2_mobile_manipulator_ros/CMakeLists.txt b/ocs2_robotic_examples/ocs2_mobile_manipulator_ros/CMakeLists.txt
index 6831c0606..1b94f1b78 100644
--- a/ocs2_robotic_examples/ocs2_mobile_manipulator_ros/CMakeLists.txt
+++ b/ocs2_robotic_examples/ocs2_mobile_manipulator_ros/CMakeLists.txt
@@ -33,8 +33,10 @@ find_package(Boost REQUIRED COMPONENTS
   filesystem
 )
 
-find_package(PkgConfig REQUIRED)
-pkg_check_modules(pinocchio REQUIRED pinocchio)
+find_package(pinocchio REQUIRED)
+if(TARGET pinocchio::pinocchio)
+  set(pinocchio_LIBRARIES pinocchio::pinocchio)
+endif()
 
 find_package(Eigen3 3.3 REQUIRED NO_MODULE)
 
PATCH

cd "${OCS2_DIR}"

if git apply --reverse --check "${PATCH_FILE}" >/dev/null 2>&1; then
  echo "OCS2 ROS Jazzy / Pinocchio patch is already applied."
  exit 0
fi

git apply --check "${PATCH_FILE}"
git apply "${PATCH_FILE}"
echo "Applied OCS2 ROS Jazzy / Pinocchio patch."
