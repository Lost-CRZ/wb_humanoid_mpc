# Wheeled Contact MPC Design

This note records the intended wheeled-contact formulation for the whole-body MPC stack with ULH wheel units mounted under the G1 feet.

## Control Layers

The control hierarchy should stay separated:

1. Joystick command
   - Provides base-level velocity intent.
   - Does not directly command feet or wheel joints.

2. IK reference
   - Solves joint-level posture references.
   - Provides joint reference targets such as q_ref and dq_ref to MPC.

3. MPC
   - Tracks the base motion target and IK joint references.
   - Optimizes dynamically feasible contact wrenches, joint accelerations, and virtual rolling contact commands.

4. Lower wheel-speed tracker
   - Runs independently below MPC.
   - Converts each optimized foot command into ULH steering and wheel spin commands.

MPC should not directly control ULH wheel joints in this first formulation. The MPC output is a foot-level rolling command, and the lower tracker owns the wheel kinematics and speed tracking.

## State And Input

The whole-body MPC state remains the floating-base rigid-body state:

$$
x = [q_b, q_j, v_b, \dot q_j]
$$

The MPC input is extended with a virtual rolling contact command for each foot:

$$
u = [W_l, W_r, c_l, c_r, \ddot q_j]
$$

where each contact command is defined in the corresponding foot contact frame:

$$
c_i = [v_x, v_y, \omega_z]_i
$$

The command c_i is not a wheel motor command. It is the planar rolling/contact twist that MPC chooses for each stance foot. The lower wheel-speed tracker maps it to the actual ULH wheel steering and spin velocities later.

## Rigid-Body Dynamics

The rigid-body dynamics remain the standard floating-base constrained dynamics:

$$
M(q)\ddot q + h(q, \dot q) = S^T\tau + J_c(q)^T W
$$

In the current acceleration-input MPC structure:

$$
\ddot q_j
$$

and the contact wrenches W are optimized, while the floating-base acceleration is determined from the floating-base dynamics. Joint torques are recovered later for the low-level joint controller.

The virtual contact commands c_l and c_r do not add direct forces to the dynamics. They enter through the stance contact kinematic constraints.

## Wheeled Stance Constraint

For a stance contact, the foot is no longer a zero-twist flat foot. Instead, the contact can roll or slide in the horizontal plane while keeping vertical contact and flat support constraints.

For each stance foot:

$$
v_x^{foot} - c_{v_x} = 0
$$

$$
v_y^{foot} - c_{v_y} = 0
$$

$$
v_z^{contact} + k_z(z_{contact} - z_{ground}) = 0
$$

$$
\omega_x^{foot} + k_r e_{roll} = 0
$$

$$
\omega_y^{foot} + k_p e_{pitch} = 0
$$

$$
\omega_z^{foot} - c_{\omega_z} = 0
$$

This creates the missing relationship between base motion and the MPC-selected foot command. The contact twist is computed from the robot state:

$$
v_{contact}^{world} =
v_{base}^{world}
+ \omega_{base}^{world} \times r_{base\_to\_contact}^{world}
+ J_{leg}(q)\dot q_j
$$

The optimizer must choose c_l and c_r consistently with the robot state, joint motion, contact wrenches, and the base target. A commanded base velocity therefore drives the optimizer to produce meaningful per-foot rolling commands.

## Wheel Height Offset

The vertical contact constraint must use the effective wheel-ground contact height, not the old flat-foot sole height.

If the constrained frame is a support or ankle-mounted frame, use:

$$
z_{contact} = z_{support} - h_{wheel}
$$

and constrain:

$$
z_{contact} = z_{ground}
$$

The cleaner implementation is to create or configure explicit effective contact frames, such as left_wheel_contact and right_wheel_contact, located at the wheel-ground contact point. Then the height constraint is simply:

$$
z_{wheel\_contact} = z_{ground}
$$

The wheel height h_wheel should be configurable from the task config or YAML so the model can be tuned against the actual ULH wheel geometry.

## MPC Costs And Limits

The extended input should be regularized in the R matrix:

$$
R_c = diag(w_{v_x}, w_{v_y}, w_{\omega_z})
$$

for each foot command. Limits should also be configured:

$$
|c_{v_x}| \le v_{x,max}
$$

$$
|c_{v_y}| \le v_{y,max}
$$

$$
|c_{\omega_z}| \le \omega_{z,max}
$$

Foot position relative to the base can be added later as a soft regularization if the optimizer spreads the legs into undesirable poses. It should not be the primary wheeled-contact command, because that would make the contact layer act like a leg placement planner and can fight the IK posture reference.

## Runtime Interface

The MPC/MRT controller should expose the optimized contact commands through a small output API or callback:

```text
left:  [vx, vy, wz] in left foot contact frame
right: [vx, vy, wz] in right foot contact frame
```

The ROS wrapper can publish these as TwistStamped messages with the foot contact frame as header.frame_id. The lower wheel-speed tracker subscribes to those messages and performs the independent wheel-level control.

## Assumptions

- The foot command frame is each foot contact frame.
- The wheeled-contact mode uses all-stance gait for the first version.
- ULH wheel joints remain outside MPC state and control dimensions.
- Wheel height is configurable and should not be hard-coded into the constraint class.
