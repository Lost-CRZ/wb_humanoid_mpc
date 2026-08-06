# Sliding-Wheel MPC Force Interface

## Current Bug

The legacy sliding-contact MPC treats `Fx/Fy` as free horizontal contact force inputs. On ULH that creates an invalid actuation path: the MPC can accelerate the upper G1 base using fake leg-ground horizontal force.

For ULH, horizontal contact force must be provided by the 2WD2WS lower unit. The upper whole-body MPC should command the desired sliding/contact planar acceleration, then derive the horizontal force required by the constrained dynamics.

## Core Formulation

State and input:

```text
x = [q_b, q_j, qd_b, qd_j]
u = [a_l_xy, Fz_l, M_l, a_r_xy, Fz_r, M_r, qdd_j]
```

Internal constrained dynamics:

```text
M_bb qdd_b - J_xy_b^T lambda_xy =
    J_zm_b^T W_zm - h_b - M_bj qdd_j

J_xy_b qdd_b =
    a_contact_xy_cmd - J_xy_j qdd_j - Jdot_xy qd
```

Solve:

```text
[ M_bb   -J_xy_b^T ] [ qdd_b    ] = [ rhs_dyn ]
[ J_xy_b     0     ] [ lambda_xy]   [ rhs_acc ]
```

where:

```text
lambda_xy = horizontal contact force required by the commanded foot acceleration
```

## Responsibility Split

The MPC chooses desired sliding/contact acceleration. The dynamics model derives `lambda_xy` from the internal KKT solve. MRT inverse dynamics reconstructs the contact wrench using `lambda_xy`, `Fz`, and contact moments, then feeds the upper G1 torque calculation with that reconstructed wrench.

The 2WD2WS lower QP is responsible for realizing the requested planar support and propulsion force. Its command input therefore carries desired local velocity, desired local acceleration, and desired local planar force.

## Sign Convention

`lambda_xy` is the horizontal force applied on the robot, specifically on the upper G1 through the contact interface. The 2WD2WS target planar force uses the same sign.

Positive local rolling force should map to positive drive torque. A positive commanded local rolling acceleration should therefore produce positive reconstructed rolling force, positive wheel drive torque target, and positive pelvis velocity response when the lower QP is not saturated.

## Implementation Plan

Add the new MPC path without modifying legacy MPC behavior:

- `WBMpcSlidingWheelInterface`
- `WBSlidingWheelMpcRobotModelTpl`
- `WBSlidingWheelDynamicsAD`

Add policy accessors:

- `getContactPlanarAcceleration(input, contactIndex)`
- `getReconstructedContactWrench(state, input, contactIndex)`

Add the MRT inverse-dynamics path:

- Compute `qdd_b`, `lambda_xy`, and the reconstructed wrench.
- Feed upper G1 torque computation with the reconstructed wrench.
- Pass desired local acceleration and desired local planar force to the 2WD2WS controller.

Extend the 2WD2WS lower input with:

- Desired local velocity.
- Desired local acceleration.
- Desired local planar force.

Add lower QP force tracking cost in addition to velocity tracking. Add a launch selector so the default ULH full-IK path uses the new sliding-wheel MPC while the old sliding MPC remains selectable/importable.

## Validation Plan

Dummy validation:

- Verify the MPC policy publishes stable acceleration slots and reconstructed `lambda_xy`.
- Verify the old MPC launch still runs with `mpc_input_mode:=free_wrench`.

MuJoCo validation:

- PD only.
- MPC q/dq only.
- Full feedforward.

Required sign smoke:

- Command small `+ax`.
- Expect `+lambda_x`, positive local wheel force/torque, and positive pelvis `vx`.

## Assumptions And Risks

Assumptions:

- Acceleration slots are world-frame contact planar acceleration.
- 2WD2WS provides the horizontal support and propulsion force to the upper G1.

Risks:

- CppAD model regeneration may be required for new dynamics or costs.
- Contact wrench, wheel joint axis, and local-frame signs may mismatch.
- Lower QP saturation may prevent realizing `lambda_xy`; diagnostics should make this visible.
- The internal KKT solve may be poorly conditioned near poor contact geometry; add validation and fallback checks around that path.
