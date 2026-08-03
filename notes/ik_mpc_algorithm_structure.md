# IK, MPC, Dummy, and MuJoCo Algorithm Structure

This note summarizes the current algorithm layout for the G1 whole-body MPC stack, the IK reference path, the standalone IK path, and the two simulation backends.

## Main Layers

The repository has three closely related runtime paths:

1. Standalone IK
   - Packages: `full_ik_solver`, `placo_arm_ik`, `placo_leg_ik`
   - Purpose: solve joint targets directly from TF/controller targets and publish `/joint_states`.

2. IK + whole-body MPC
   - Packages: `ik_wb_mpc`, `humanoid_wb_mpc`, `humanoid_wb_mpc_ros2`
   - Purpose: convert hand target TFs into MPC reference trajectories, then let OCS2 SQP solve a dynamically feasible whole-body trajectory.

3. Simulation backends
   - Dummy sim: rolls out the OCS2 model.
   - MuJoCo sim: runs physics and applies MPC joint actions to MuJoCo actuators.

## Standalone Full IK

Important files:

- `humanoid_nmpc/full_ik_solver/src/full_ik_solver.cpp`
- `humanoid_nmpc/full_ik_solver/docs/full_ik_solver_design.md`
- `humanoid_nmpc/placo_arm_ik/src/placo_arm_ik_solver.cpp`
- `humanoid_nmpc/placo_leg_ik/src/placo_leg_ik_solver.cpp`

Runtime flow:

```text
Pico / TF targets / buttons
        |
        v
FullIkSolverNode
        |
        v
FullIkSolver::computeOnce()
        |
        +-- update posture targets
        |      pelvis height
        |      stance width
        |      stance foot targets
        |
        +-- run left/right leg Placo IK
        |      foot target mode or upper-body/base target mode
        |      flat-foot orientation
        |      optional knee guide
        |
        +-- run left/right arm Placo IK workers
        |      wrist pose target
        |      optional elbow guide
        |
        +-- merge base + legs + arms into full G1 state
        |
        +-- compute full-body CoM and support polygon
        |
        +-- accept, scale, or hold candidate state
        |
        v
publish joint_states, pelvis TF, status, CoM/support markers
```

This path is not a monolithic whole-body QP. It is independent limb IK plus an integration/support filter.

Arm IK solver structure:

```text
PlacoArmIkSolver
        |
        +-- load URDF with visual/collision stripped
        +-- create Placo RobotWrapper
        +-- mask floating base
        +-- enable joint and velocity limits
        +-- add soft end-effector frame task
        +-- optionally add soft elbow guide task
        +-- add regularization task
        |
        v
step()
        |
        +-- check position/orientation deadbands
        +-- update target task
        +-- solve Placo kinematics
        +-- update robot kinematics
```

Leg IK solver structure:

```text
PlacoLegIkSolver
        |
        +-- load URDF with visual/collision stripped
        +-- create Placo RobotWrapper
        +-- optionally anchor contact frame
        +-- enable joint and optional velocity limits
        +-- add frame target task
        +-- add hard flat-foot orientation task when unanchored
        +-- optionally add knee guide task
        +-- add regularization task
        |
        v
step()
        |
        +-- check position/orientation/knee deadbands
        +-- update target/contact/orientation tasks
        +-- solve Placo kinematics
        +-- update robot kinematics
```

## IK + Whole-Body MPC

Important files:

- `humanoid_nmpc/ik_wb_mpc/src/IkWbMpcReferenceManager.cpp`
- `humanoid_nmpc/ik_wb_mpc/src/PlacoWholeBodyIkReference.cpp`
- `humanoid_nmpc/humanoid_wb_mpc_ros2/src/WBMpcIkSqpNode.cpp`
- `humanoid_nmpc/humanoid_wb_mpc_ros2/src/WBMpcIkRobotSim.cpp`
- `robot_models/unitree_g1/g1_wb_mpc/launch/ik_sqp.launch.py`
- `robot_models/unitree_g1/g1_wb_mpc/launch/ik_mujoco_sim.launch.py`

Reference generation flow:

```text
Pico target TFs:
  torso_link -> g1_left_hand_target
  torso_link -> g1_right_hand_target
        |
        v
IkWbMpcReferenceManager::lookupTargetPoses()
        |
        v
PlacoWholeBodyIkReference::compute()
        |
        +-- initialize from current MPC joint state
        +-- advance persistent arm IK state to current time
        +-- rollout arm IK over MPC horizon
        +-- output q(t), dq(t) samples
        |
        v
TargetTrajectories
        |
        +-- state = [current base pose, IK joint q, zero base velocity, IK joint dq]
        +-- input = zeros
        +-- mode schedule = forced stance
        |
        v
OCS2 SQP MPC
```

In the current IK-MPC bridge, Placo mainly generates arm joint references. The base pose is copied from the current MPC state, and `IkWbMpcReferenceManager::modifyReferences()` forces the mode schedule into stance.

## Whole-Body MPC Core

Important files:

- `humanoid_nmpc/humanoid_wb_mpc/src/WBMpcInterface.cpp`
- `humanoid_nmpc/humanoid_wb_mpc/include/humanoid_wb_mpc/common/WBAccelMpcRobotModel.h`
- `humanoid_nmpc/humanoid_wb_mpc/src/dynamics/WBAccelDynamicsAD.cpp`
- `humanoid_nmpc/humanoid_wb_mpc/src/dynamics/DynamicsHelperFunctions.cpp`

State vector:

```text
x = [
  base position,
  base Euler ZYX,
  joint positions,
  base linear velocity,
  base Euler-rate,
  joint velocities
]
```

Input vector:

```text
u = [
  left contact wrench,
  right contact wrench,
  joint accelerations
]
```

Optimal control problem layout:

```text
WBMpcInterface
        |
        +-- load task/reference/model settings
        +-- build Pinocchio model
        +-- build WBAccelMpcRobotModel
        +-- build reference manager
        |
        v
OptimalControlProblem
        |
        +-- dynamics: WBAccelDynamicsAD
        |      xdot = [qdot, qdd]
        |      base acceleration from Pinocchio mass matrix, nonlinear effects, and contact wrenches
        |      joint acceleration directly from input
        |
        +-- costs
        |      state/input quadratic cost
        |      terminal cost
        |      foot task-space tracking cost
        |
        +-- constraints
               joint limits
               foot collision
               friction cone
               contact moment XY
               zero wrench for inactive contacts
               stance foot zero/normal acceleration constraints
               optional mimic joint constraints
```

## MPC Policy to Joint Control

Important file:

- `humanoid_nmpc/humanoid_wb_mpc/src/mrt/WBMpcMrtJointController.cpp`

Runtime control loop:

```text
robot state
   |
   v
convert to MPC observation
   |
   v
MRT interface evaluates latest MPC policy
   |
   +-- desired joint position from policy state
   +-- desired joint velocity from policy state/input
   +-- feedforward torque from inverse dynamics
   |
   v
RobotJointAction:
  q_des
  qd_des
  kp = 1200
  kd = 10
  feed_forward_effort
```

The low-level command is effectively PD tracking of the MPC desired joint position/velocity plus inverse-dynamics feedforward torque.

Before the first MPC policy arrives, the controller applies weight-compensating torque.

## Dummy Simulation

Important files:

- `humanoid_nmpc/humanoid_wb_mpc_ros2/src/WBMpcDummySimNode.cpp`
- `robot_models/unitree_g1/g1_wb_mpc/launch/dummy_sim.launch.py`
- `robot_models/unitree_g1/g1_wb_mpc/launch/ik_sqp.launch.py`

Normal dummy MPC launch:

```text
MPC node
  +
dummy sim node
  |
  v
MRT_ROS_Dummy_Loop rolls out OCS2 dynamics
  |
  v
visualization
```

IK dummy launch:

```text
pico_tf_broadcaster or static test TFs
        |
        v
humanoid_wb_mpc_ik_sqp_node
        |
        v
humanoid_wb_mpc_dummy_sim_node
```

The dummy backend is mainly for fast algorithm visualization/testing. It does not run MuJoCo physics.

## MuJoCo Simulation

Important files:

- `humanoid_nmpc/humanoid_wb_mpc_ros2/src/WBMpcRobotSim.cpp`
- `humanoid_nmpc/humanoid_wb_mpc_ros2/src/WBMpcIkRobotSim.cpp`
- `robot_runtime/mujoco_sim_interface/src/MujocoSimInterface.cpp`
- `robot_models/unitree_g1/g1_wb_mpc/launch/mujoco_sim.launch.py`
- `robot_models/unitree_g1/g1_wb_mpc/launch/ik_mujoco_sim.launch.py`

MuJoCo runtime flow:

```text
load URDF + MuJoCo XML
        |
        v
initialize RobotState from MPC initial state
        |
        v
MujocoSimInterface
        |
        +-- map MuJoCo joints/actuators to RobotDescription joints
        +-- read qpos/qvel/contact sensors into RobotState
        +-- apply RobotJointAction to MuJoCo actuators
        |
        v
WBMpcMrtJointController loop at 500 Hz
        |
        +-- update observation from MuJoCo
        +-- evaluate MPC policy
        +-- compute inverse-dynamics torques
        +-- apply joint action
```

For IK + MuJoCo, `humanoid_wb_mpc_ik_sim` combines the IK reference manager, SQP MPC, MuJoCo interface, and MRT joint controller in one process.

## One-Line Summary

Placo IK generates arm/limb kinematic targets, OCS2 SQP MPC optimizes dynamically feasible whole-body motion, contact wrench, and joint acceleration trajectories, MRT converts the policy into PD plus inverse-dynamics torque commands, and dummy/MuJoCo differ by whether the plant is an OCS2 rollout or actual MuJoCo physics.
