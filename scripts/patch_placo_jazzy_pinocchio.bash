#!/usr/bin/env bash
#
# Apply local ROS Jazzy / Pinocchio compatibility patches to lib/placo.
# This is useful because lib/placo is a nested git repository, so the
# top-level wb_humanoid_mpc repository only records "modified content".

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PLACO_DIR="${REPO_ROOT}/lib/placo"

if [ ! -d "${PLACO_DIR}/.git" ] && ! git -C "${PLACO_DIR}" rev-parse --git-dir >/dev/null 2>&1; then
  echo "error: ${PLACO_DIR} is not a git working tree" >&2
  exit 1
fi

PINOCCHIO_PATCH_FILE="$(mktemp)"
PYTHON_GUARD_PATCH_FILE="$(mktemp)"
cleanup() {
  rm -f "${PINOCCHIO_PATCH_FILE}" "${PYTHON_GUARD_PATCH_FILE}"
}
trap cleanup EXIT

apply_patch_if_needed() {
  local name="$1"
  local patch_file="$2"

  if git apply --reverse --check "${patch_file}" >/dev/null 2>&1; then
    echo "${name} patch is already applied."
    return
  fi

  git apply --check "${patch_file}"
  git apply "${patch_file}"
  echo "Applied ${name} patch."
}

cat >"${PINOCCHIO_PATCH_FILE}" <<'PATCH'
diff --git a/src/placo/model/robot_wrapper.cpp b/src/placo/model/robot_wrapper.cpp
index 152501c..98c8a2f 100644
--- a/src/placo/model/robot_wrapper.cpp
+++ b/src/placo/model/robot_wrapper.cpp
@@ -328,7 +328,7 @@ void RobotWrapper::compute_hessians()
 Eigen::MatrixXd RobotWrapper::get_frame_hessian(FrameIndex frame, int joint_v_index)
 {
   // Frame parent joint index
-  pinocchio::JointIndex joint_id = model.frames[frame].parent;
+  pinocchio::JointIndex joint_id = model.frames[frame].parentJoint;
   pinocchio::SE3 T = model.frames[frame].placement;
 
   pinocchio::Tensor<double, 3, 0> H = pinocchio::getJointKinematicHessian(model, *data, joint_id, pinocchio::LOCAL);
PATCH

cat >"${PYTHON_GUARD_PATCH_FILE}" <<'PATCH'
diff --git a/CMakeLists.txt b/CMakeLists.txt
index 2b6c888..494df13 100644
--- a/CMakeLists.txt
+++ b/CMakeLists.txt
@@ -12,6 +12,7 @@ find_package(jsoncpp REQUIRED)
 set(CMAKE_CXX_STANDARD 17)
 set(CMAKE_CXX_STANDARD_REQUIRED ON)
 set(CMAKE_CXX_EXTENSIONS OFF)
+option(PLACO_BUILD_PYTHON "Build PlaCo Python bindings" ON)
 
 # Maybe this should not be done globally but only for placo's targets
 set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC")
@@ -138,6 +139,7 @@ if(TARGET rhoban_utils)
   target_link_libraries(libplaco PUBLIC rhoban_utils)
 endif ()
 
+if(PLACO_BUILD_PYTHON)
 set(CMAKE_SHARED_MODULE_PREFIX "")
 
 find_package(Python3 REQUIRED)
@@ -177,16 +179,23 @@ ADD_CUSTOM_TARGET(placo_utils_files ALL
                   ${CMAKE_CURRENT_SOURCE_DIR}/python/placo_utils
                   ${CMAKE_BINARY_DIR}/${PYTHON_SITELIB}/placo_utils
                   )
+endif()
 
 if (APPLE)
+if(PLACO_BUILD_PYTHON)
 set_target_properties(placo PROPERTIES INSTALL_RPATH "@loader_path/../..")
+endif()
 set_target_properties(libplaco PROPERTIES INSTALL_RPATH "@loader_path")
 else()
+if(PLACO_BUILD_PYTHON)
 set_target_properties(placo PROPERTIES INSTALL_RPATH "\$ORIGIN/../..")
+endif()
 set_target_properties(libplaco PROPERTIES INSTALL_RPATH "\$ORIGIN")
 endif()
 
 install(TARGETS libplaco DESTINATION lib)
+if(PLACO_BUILD_PYTHON)
 install(TARGETS placo DESTINATION ${PYTHON_SITELIB})
 install(FILES ${CMAKE_BINARY_DIR}/${PYTHON_SITELIB}/placo.pyi DESTINATION ${PYTHON_SITELIB})
 install(DIRECTORY ${CMAKE_BINARY_DIR}/${PYTHON_SITELIB}/placo_utils DESTINATION ${PYTHON_SITELIB})
+endif()
PATCH

cd "${PLACO_DIR}"
apply_patch_if_needed "PlaCo ROS Jazzy / Pinocchio API" "${PINOCCHIO_PATCH_FILE}"
apply_patch_if_needed "PlaCo Python build guard" "${PYTHON_GUARD_PATCH_FILE}"
