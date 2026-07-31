# Full IK Solver Design

## Purpose

`full_ik_solver` is the integrated runtime package for Pico-driven G1 IK. It combines hand tracking, lower posture control, floating-base visualization, CoM/support visualization, and full `/joint_states` output in one node.

The package is intentionally not a monolithic whole-body MPC-style QP. Each IK component solves its own local task, then the integration layer checks full-body support feasibility.

## Architecture

- `pico_tf_broadcaster` remains external and publishes Pico controller/head TFs, retargeted G1 hand targets, and `/pico/buttons`.
- The lower posture solver owns pelvis height, lateral stance spacing, stance foot `z`, and flat-foot constraints.
- The left and right arm solvers own their own wrist targets and optional elbow guide targets.
- The full IK node merges the independent solver outputs into one full G1 state.
- The support filter evaluates full-body CoM against the stance support polygon and can reject lower-priority updates when they would move CoM outside support.

## Runtime Flow

1. Read `/joint_states` if available, otherwise self-integrate the last accepted output.
2. Read `/pico/buttons`.
3. Read retargeted hand target TFs:
   - `g1_left_hand_target`
   - `g1_right_hand_target`
4. Run lower posture IK from button commands.
5. Transform hand targets into the current torso frame and run independent left/right arm IK.
6. Validate arm IK candidates before accepting them.
7. Merge lower and arm joint outputs into a full 29-joint G1 state.
8. Compute full-body CoM and support polygon.
9. If support is valid, publish the candidate state.
10. If support is invalid, hold lower-priority updates and publish a status warning.

## IK Failure Policy

Arm IK candidates are not trusted just because the solver returned joint values. The full integration node rejects an arm update when:

- the solver throws
- the returned joint vector has the wrong size
- any returned joint is non-finite
- the per-tick joint delta is too large
- the full G1 end-effector pose remains too far from the requested target

Rejected arm IK is replaced with the last accepted arm state, or with the current seed if no accepted state exists yet. The reverted state is the one published and passed to self-integration, so a failed IK update cannot become the next internal seed.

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
- `/full_ik/base_target`
- `/full_ik/left_hand_target`
- `/full_ik/right_hand_target`
- `/full_ik/com`
- `/full_ik/support_polygon`
- `/full_ik/g1_xy_projection`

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
