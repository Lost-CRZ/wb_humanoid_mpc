SHELL := /bin/bash

############################################################
# Standard Configuration 
############################################################
mkfile_path := $(abspath $(lastword $(MAKEFILE_LIST)))
current_path := $(dir $(mkfile_path))
current_dir := $(notdir $(patsubst %/,%,$(dir $(mkfile_path))))
build_dir ?= $(abspath $(lastword $(MAKEFILE_LIST))/../../..)

CCACHE_DIR := $(build_dir)/.ccache

ros_source_file := /bin/ros_setup.sh

ifeq ("$(wildcard /opt/ros/jazzy/setup.bash)","")
    ifeq ("$(wildcard $(ros_source_file))","")
        ros_source_file := /opt/ros/humble/setup.bash
    endif
else
    ifeq ("$(wildcard $(ros_source_file))","")
        ros_source_file := /opt/ros/jazzy/setup.bash
    endif
endif

LINKER_FLAGS = "$(shell python3-config --ldflags --embed)"

# Find ROS2 packages in a given directory, two levels deep, and return only the package name
define find_ros2_packages
$(shell \
    for dir in $$(find $(1) -mindepth 1 -maxdepth 2 -type d); do \
        if [ -f "$$dir/CMakeLists.txt" ] && [ -f "$$dir/package.xml" ]; then \
            basename $$dir; \
        fi; \
    done)
endef

define find_ros2_python_packages
$(shell \
    for dir in $$(find $(1) -mindepth 1 -maxdepth 2 -type d); do \
        if [ -f "$$dir/setup.py" ] && [ -f "$$dir/package.xml" ] && [[ "$$(basename $$dir)" == *_py ]]; then \
            basename $$dir; \
        fi; \
    done)
endef

# Individual package lists from specific subdirectories
NMPC_PACKAGES := $(call find_ros2_packages,$(current_path)/humanoid_nmpc)

ROBOT_MODEL_PACKAGES := $(call find_ros2_packages,$(current_path)/robot_models)

RUNTIME_PACKAGES := $(call find_ros2_packages,$(current_path)/robot_runtime)

VENDOR_PACKAGES := placo_vendor pico_tf_broadcaster

# Unified package list
PACKAGES ?= $(VENDOR_PACKAGES) $(NMPC_PACKAGES) $(ROBOT_MODEL_PACKAGES) $(RUNTIME_PACKAGES)

############################################################
# Customizable Configuration - User can override these
############################################################
BUILD_TYPE ?= Release
BUILD_TESTING ?= ON
BUILD_WITH_NINJA ?= ON
PARALLEL_JOBS ?= 6
CPP_VERSION ?= -std=c++20
PICO_PUBLISH_TF ?=
PICO_PUBLISH_JOYSTICK ?=
PICO_PUBLISH_BUTTON_EVENTS ?=
MPC_INPUT_MODE ?= sliding_wheel
G1_WB_MPC_CONFIG_DIR := $(build_dir)/install/g1_wb_mpc/share/g1_wb_mpc/config/mpc
MPC_CONFIG_NAME ?= $(if $(filter sliding_wheel,$(MPC_INPUT_MODE)),$(G1_WB_MPC_CONFIG_DIR)/task_full_ik_sliding_wheel.info,$(G1_WB_MPC_CONFIG_DIR)/task_full_ik_sliding.info)

############################################################
# Set flags based on configuration 
############################################################

COMMON_CMAKE_ARGS ?= \
	-DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
	-DCMAKE_BUILD_TYPE=$(BUILD_TYPE) \
	-DBUILD_TESTING=$(BUILD_TESTING) \
	-DCMAKE_SHARED_LINKER_FLAGS=$(LINKER_FLAGS) \
	-DCMAKE_CXX_FLAGS=$(CPP_VERSION)

# Conditionally add flags specific for the Ninja build system
ifeq ($(BUILD_WITH_NINJA), ON)
	BUILD_SYSTEM=Ninja
	EVENT_HANDLERS=--event-handlers=console_cohesion+
	# Include ccache specific flags for Ninja builds
	COMMON_CMAKE_ARGS += \
	-G${BUILD_SYSTEM} \
	-DCMAKE_C_COMPILER_LAUNCHER=ccache \
	-DCMAKE_CXX_COMPILER_LAUNCHER=ccache
else
	BUILD_SYSTEM="Unix Makefiles"
	# Just specify the generator for non-Ninja builds
	COMMON_CMAKE_ARGS += \
	-G${BUILD_SYSTEM}
endif

COMMON_COLCON_BUILD_FLAGS ?= \
	--parallel-workers=${PARALLEL_JOBS} \
	${EVENT_HANDLERS} \
	--symlink-install \
	--build-base $(build_dir)/build \
	--install-base $(build_dir)/install

############################################################
# Define build and test targets
############################################################
PICO_OUTPUT_LAUNCH_ARGS = \
	$(if $(strip $(PICO_PUBLISH_TF)),pico_publish_tf:=$(PICO_PUBLISH_TF)) \
	$(if $(strip $(PICO_PUBLISH_JOYSTICK)),pico_publish_joystick:=$(PICO_PUBLISH_JOYSTICK)) \
	$(if $(strip $(PICO_PUBLISH_BUTTON_EVENTS)),pico_publish_button_events:=$(PICO_PUBLISH_BUTTON_EVENTS))

define default-build-package
	cd ${build_dir} && \
	export MAKEFLAGS="-j ${PARALLEL_JOBS} -d" && \
	source ${ros_source_file} && \
	colcon build ${COMMON_COLCON_BUILD_FLAGS} --packages-up-to $(1) \
	--cmake-args ${COMMON_CMAKE_ARGS} $(EXTRA_CMAKE_ARGS) && \
	source $(build_dir)/install/local_setup.bash
endef

define default-build-python-package
	cd ${build_dir} && \
	source ${ros_source_file} && \
	colcon build ${COMMON_COLCON_BUILD_FLAGS} --packages-up-to $(1)
endef

define default-test-package
  cd ${build_dir} && \
  source ${ros_source_file} && \
  source $(build_dir)/install/local_setup.bash && \
  colcon test --packages-select $(1) --event-handlers console_direct+ --return-code-on-test-failure
endef

############################################################
# Command Line Interface
############################################################
.PHONY: build-all build-debug build-release build-relwithdebinfo build build-ulh-mpc build-sliding-wheel-mpc \
        test-all test \
        launch launch-ulh-dummy launch-ulh-mujoco launch-ulh-mujoco-pd-only launch-ulh-mujoco-mpc-pd \
        launch-g1-dummy-sim launch-g1-sim launch-wb-g1-dummy-sim \
        launch-g1-leg-ik launch-g1-lower-posture launch-g1-full-ik \
        launch-wb-g1-ik-sqp launch-wb-g1-full-ik-sliding-sqp \
        launch-wb-g1-full-ik-sliding-dummy \
        launch-wb-g1-full-ik-sliding-ulh-mujoco \
        launch-wb-g1-full-ik-sliding-ulh-mujoco-pd-only \
        launch-wb-g1-full-ik-sliding-ulh-mujoco-mpc-pd \
        launch-wb-g1-ik-sim launch-wb-g1-sim \
        monitor-wb-g1-pico-cmd monitor-wb-g1-torque-margin \
        run-ocs2-tests run-mpc-tests echo-packages update-submodules git-lfs clean-ws clean-cppad format \
        $(addprefix build-,$(PACKAGES)) $(addprefix test-,$(PACKAGES))

build-all:
	$(call default-build-package,$(PACKAGES))

$(addprefix build-,$(PACKAGES)):
	$(call default-build-package,$(patsubst build-%,%,$@))

build:
	@$(if $(PKG),$(call default-build-package,$(PKG)),@echo "Please specify a package to build by setting the PKG variable. Example: make build PKG=package_name")

build-ulh-mpc:
	@$(MAKE) build PKG=humanoid_wb_mpc_ros2

build-sliding-wheel-mpc: build-ulh-mpc

build-debug:
	@$(MAKE) BUILD_TYPE=Debug $(if $(PKG),build PKG=$(PKG),build-all)

build-release:
	@$(MAKE) BUILD_TYPE=Release BUILD_TESTING=OFF $(if $(PKG),build PKG=$(PKG),build-all)

build-relwithdebinfo:
	@$(MAKE) BUILD_TYPE=RelWithDebInfo $(if $(PKG),build PKG=$(PKG),build-all)


test-all: $(addprefix test-,$(PACKAGES))

$(addprefix test-,$(PACKAGES)):
	$(call default-test-package,$(patsubst test-%,%,$@))

test:
	@$(if $(PKG),$(call default-test-package,$(PKG)),@echo "Please specify a package to test by setting the PKG variable. Example: make test PKG=package_name")

echo-packages:
	@echo "Packages to be built: $(PACKAGES)"

update-submodules:
	git submodule update --init --recursive

git-lfs:
	git lfs install && git lfs pull

clean-ws:
	cd ${build_dir} && \
	rm -rf build install log .ccache

clean-cppad:
	cd ${build_dir} && \
	rm -rf cppad_code_gen

format:
	find . -name "lib" -prune -o \( -name "*.cpp" -o -name "*.h" -o -name "*.hpp" \) -print | xargs clang-format -i && \
	black . --exclude="lib/"

launch-g1-dummy-sim:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_centroidal_mpc dummy_sim.launch.py 

launch-g1-sim:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_centroidal_mpc mujoco_sim.launch.py 


launch-wb-g1-dummy-sim:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_wb_mpc dummy_sim.launch.py 

launch-g1-leg-ik:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch placo_leg_ik placo_leg_ik_rviz.launch.py $(ARGS)

launch-g1-lower-posture:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch lower_posture_controller lower_posture_controller.launch.py $(ARGS)

launch-g1-full-ik:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch full_ik_solver full_ik_solver.launch.py $(ARGS)

launch-wb-g1-ik-sqp:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_wb_mpc ik_sqp.launch.py $(ARGS)

launch-wb-g1-full-ik-sliding-sqp:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_wb_mpc full_ik_sliding_sqp.launch.py config_name:=$(MPC_CONFIG_NAME) mpc_input_mode:=$(MPC_INPUT_MODE) $(ARGS)

launch-ulh-dummy: launch-wb-g1-full-ik-sliding-dummy

launch-wb-g1-full-ik-sliding-dummy:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_wb_mpc full_ik_sliding_sqp.launch.py config_name:=$(MPC_CONFIG_NAME) mpc_input_mode:=$(MPC_INPUT_MODE) ulh_mujoco:=false \
		$(PICO_OUTPUT_LAUNCH_ARGS) $(ARGS)

launch: launch-ulh-mujoco

launch-ulh-mujoco: launch-wb-g1-full-ik-sliding-ulh-mujoco

launch-ulh-mujoco-pd-only: launch-wb-g1-full-ik-sliding-ulh-mujoco-pd-only

launch-ulh-mujoco-mpc-pd: launch-wb-g1-full-ik-sliding-ulh-mujoco-mpc-pd

launch-wb-g1-full-ik-sliding-ulh-mujoco:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_wb_mpc full_ik_sliding_sqp.launch.py config_name:=$(MPC_CONFIG_NAME) mpc_input_mode:=$(MPC_INPUT_MODE) ulh_mujoco:=true use_sim_time:=true \
		pico_target_fallback_enabled:=false \
		$(PICO_OUTPUT_LAUNCH_ARGS) $(ARGS)

launch-wb-g1-full-ik-sliding-ulh-mujoco-pd-only:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_wb_mpc full_ik_sliding_sqp.launch.py config_name:=$(MPC_CONFIG_NAME) mpc_input_mode:=$(MPC_INPUT_MODE) ulh_mujoco:=true use_sim_time:=true \
		pico_target_fallback_enabled:=false ulh_mujoco_enable_mpc_command:=false ulh_mujoco_enable_feedforward:=false \
		$(PICO_OUTPUT_LAUNCH_ARGS) $(ARGS)

launch-wb-g1-full-ik-sliding-ulh-mujoco-mpc-pd:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_wb_mpc full_ik_sliding_sqp.launch.py config_name:=$(MPC_CONFIG_NAME) mpc_input_mode:=$(MPC_INPUT_MODE) ulh_mujoco:=true use_sim_time:=true \
		pico_target_fallback_enabled:=false ulh_mujoco_enable_mpc_command:=true ulh_mujoco_enable_feedforward:=false \
		$(PICO_OUTPUT_LAUNCH_ARGS) $(ARGS)

monitor-wb-g1-pico-cmd:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 run humanoid_wb_mpc_ros2 pico_command_monitor_node --ros-args $(ARGS)

monitor-wb-g1-torque-margin:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 run ulh_robot_backend ulh_torque_margin_monitor_node --ros-args $(ARGS)

launch-wb-g1-ik-sim:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_wb_mpc ik_mujoco_sim.launch.py $(ARGS)

launch-wb-g1-sim:
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	ros2 launch g1_wb_mpc mujoco_sim.launch.py 

run-ocs2-tests:
	echo "make sure you call 'make build-relwithdebinfo' to build the tests before running them." && \
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	colcon test --event-handlers console_direct+ --return-code-on-test-failure --packages-select ocs2_robotic_assets ocs2_thirdparty \
	ocs2_robotic_assets ocs2_ros2_msgs ocs2_core ocs2_oc ocs2_qp_solver ocs2_mpc ocs2_robotic_tools ocs2_ddp ocs2_ros2_interfaces ocs2_sqp ocs2_pinocchio_interface ocs2_centroidal_model

run-mpc-tests:
	echo "make sure you call 'make build-relwithdebinfo' to build the tests before running them." && \
	cd ${build_dir} && \
	source ${ros_source_file} && \
	source install/local_setup.bash && \
	colcon test --event-handlers console_direct+ --return-code-on-test-failure --packages-select humanoid_common_mpc \
	humanoid_common_mpc_ros2 humanoid_centroidal_mpc humanoid_centroidal_mpc_ros2 humanoid_wb_mpc
