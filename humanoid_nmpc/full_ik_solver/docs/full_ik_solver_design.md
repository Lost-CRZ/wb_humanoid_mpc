# Full IK Solver Design

## Purpose

`full_ik_solver` is the integrated runtime package for Pico-driven G1 IK. It combines independent arm IK, independent leg IK, posture target management, floating-base TF output, CoM/support visualization, and full `/joint_states` output in one node.

The package is intentionally not a monolithic whole-body MPC-style QP. Each IK component solves its own local task, then the integration layer checks full-body support feasibility.

## Global Coding Rules

- This package is C++ object-oriented first. Solver ownership, accepted state, config loading, visualization, and ROS transport must stay in separate classes.
- Do not add Python-like glue code or one long node file. `FullIkSolverNode` should stay ROS glue only; solver behavior belongs in solver/manager/worker classes.
- Put class files under feature/layer directories instead of adding every class to the package root. Current layout uses `arm/`, `config/`, `input/`, `leg/`, `posture/`, `support/`, `threading/`, and `visualization/`.
- Use enum-indexed containers such as `SideArray`/`LimbArray` for mirrored left/right or arm/leg data instead of adding duplicated member variables.
- New solver data interfaces should be declared in headers so other packages can reuse them without depending on node implementation files.
- A candidate IK result is never integrated until the owning class validates it and commits it as accepted state.

## Architecture

- `pico_tf_broadcaster` remains external and publishes Pico controller/head TFs, retargeted G1 hand targets, and `/pico/buttons`.
- `PicoButtonReceiver` owns Joy button parsing and consume-once command behavior. The ROS node only forwards Joy messages and consumes parsed button commands through the receiver API.
- `PostureTargetManager` owns pelvis height commands, lateral stance spacing commands, stance foot `z`, and flat-foot target generation.
- `LegPostureSolver` owns posture target generation, the left/right leg branch solvers, candidate validation, stance contact checks, and leg accepted-state commits.
- The left and right arm solvers run independently from their wrist targets and optional elbow guide targets.
- The full IK node merges the independent solver outputs into one full G1 state.
- `SupportPolygonFilter` owns support polygon construction, full-body CoM checks, arm update scaling, and arm accepted-state commits.
- `FullIkConfigLoader` owns all YAML-backed ROS parameter loading and validation.
- `FullIkThreadManager` owns the full-solver worker thread, input/output buffering, wakeup, synchronization, and shutdown.
- `ArmIkGroup` owns the left/right arm worker subsystem and presents one arm-level API to the full solver.
- `ArmIkWorker` owns one PlaCo arm solver, one target buffer, one accepted joint state, and one internal solving thread.
- `FullIkSolver` owns the solve-pass coordination, full-body kinematics model adapter, accepted joint buffers, arm group, leg posture solver, and support filter. It does not run arm, leg, or support algorithms inline.
- `FullIkSolverNode` is ROS glue only: subscriptions, TF lookup, timers, visualization, and node-level self-integration.

## Runtime Flow

1. Read `/joint_states` if available, otherwise self-integrate the last accepted output.
2. Read `/pico/buttons`.
3. Read retargeted hand target TFs:
   - `g1_left_hand_target`
   - `g1_right_hand_target`
4. Submit the latest input snapshot to the solver thread.
5. `LegPostureSolver` updates posture targets from button commands.
6. `LegPostureSolver` runs independent left/right leg IK only when posture targets change.
7. The solver thread transforms hand targets into the current torso frame and pushes them into independent arm workers.
8. Arm workers continuously solve and reject bad candidates internally.
9. The full solver samples the latest accepted arm states.
10. Merge leg and arm joint outputs into a full 29-joint G1 state.
11. `SupportPolygonFilter` computes full-body CoM and support polygon.
12. If support is valid, publish the candidate state.
13. If support is invalid, hold lower-priority updates and publish a status warning.

Button posture commands are level-triggered with repeat limited by `posture_commands.button_debounce_s`.
Holding a button continues to generate commands at the debounce interval:

- A increases stance spacing.
- B decreases stance spacing.
- X increases pelvis height.
- Y decreases pelvis height.

## IK Failure Policy

Arm IK candidates are not trusted just because the solver returned joint values. The full integration node rejects an arm update when:

- the solver throws
- the returned joint vector has the wrong size
- any returned joint is non-finite
- the per-tick joint delta is too large
- the full G1 end-effector pose remains too far from the requested target

Rejected arm IK is replaced with the last accepted arm state, or with the current seed if no accepted state exists yet. The reverted state is the one published and passed to self-integration, so a failed IK update cannot become the next internal seed.

Leg IK follows the same safety rule. A failed leg candidate, including an IK exception or a CoM-outside-support posture candidate, returns the last accepted pelvis, foot targets, and leg joint state. The rejected state is not integrated.

Stance foot contact is checked in world frame before a posture command is accepted:

- foot target z remains fixed at the last accepted stance contact height
- foot target roll/pitch are flattened to zero
- yaw is preserved so future wheel/contact sliding can still turn
- after leg IK, solved foot world XY/z must match the stance targets within `posture_commands.stance_xy_tolerance` and `posture_commands.stance_z_tolerance`

## Configuration

All runtime parameters are loaded from `config/full_ik_solver.yaml` through `FullIkConfigLoader`.

Important timing parameters:

- `publish_rate_hz`: ROS node publish/update timer.
- `solver_thread_hz`: internal full IK solving thread.
- `leg_solver.hz`: Placo leg solver integration time step.
- `arm_solver.hz`: Placo arm solver integration time step.

## Support Filter

The support filter is deliberately lightweight. It is not the main IK solver.

Current v1 behavior:

- full-body CoM is computed from the merged candidate state
- support polygon is built from stance foot rectangles
- if arm IK moves CoM outside the polygon, the integration layer first scales the arm update toward the last accepted arm state and keeps the largest safe update found by bisection
- if the scaled update is still unsafe, arm updates can be held while the previous accepted arm posture remains active

This is a lightweight one-dimensional support filter over the arm update direction. The intended next step is a small null-space QP filter over lower/posture DoFs only:

```text
constraints:
  keep foot z contact
  keep foot roll/pitch flat
  keep CoM projection inside support polygon

cost:
  minimize correction
  preserve candidate posture
  preserve requested pelvis height
  preserve requested stance spacing
```

This filter should remain a correction layer after independent IK, not replace arm/leg IK with a whole-body QP.

## ROS Interfaces

Inputs:

- `/pico/buttons`
- `/joint_states`
- TF hand target frames from `pico_tf_broadcaster`

Outputs:

- `/joint_states`
- dynamic TF `world -> pelvis`
- `/full_ik/status`
- `/full_ik/hand_targets`
- `/full_ik/com`
- `/full_ik/support_polygon`
- `/full_ik/com_projection`

## Run

```bash
make build PKG=full_ik_solver
make launch-g1-full-ik
```

Headless:

```bash
make launch-g1-full-ik ARGS="use_rviz:=false launch_pico:=false"
```

## Validation

- X/Y should move pelvis height.
- A/B should change stance spacing.
- Pico hand motion should change the corresponding arm joints.
- The pelvis TF must be dynamic, not static.
- The CoM projection and support polygon should be visible in RViz.
