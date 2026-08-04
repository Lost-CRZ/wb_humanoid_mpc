# Sliding Wheel IK-MPC Implementation Plan

This plan defines the validation path for Pico-driven full IK references and a whole-body MPC dummy rollout with ULH wheel units represented as sliding wheeled contacts.

## Goal

The immediate goal is dummy rollout validation:

1. Spawn or visualize the ULH-mounted G1 description.
2. Keep all contacts in stance.
3. Treat the wheel-supported feet as planar sliding contacts during rollout.
4. Validate the integration path:

```text
Pico command stream -> full IK dense reference -> MPC reference manager -> sliding-contact OCP -> dummy rollout
```

MuJoCo wheel actuation is intentionally out of scope for this step.

## Layer Ownership

### ROS Interface Layer

The ROS layer owns transport only.

Inputs:

- Combined Pico control message at 50 Hz.
- Current robot or simulated joint state.
- Optional TF frames for compatibility with existing Pico retargeting.

Responsibilities:

- Convert ROS messages into typed C++ snapshots.
- Push snapshots into the full IK buffered reference object.
- Start the MPC node and provide the configured reference manager.

Non-responsibilities:

- Do not solve IK in ROS callbacks.
- Do not construct target trajectories in ROS callbacks.
- Do not publish wheel commands for this validation path.

### Full IK Thread Layer

The independently running IK reference class lives in:

```text
humanoid_nmpc/ik_wb_mpc/include/ik_wb_mpc/FullIkBufferedReference.h
humanoid_nmpc/ik_wb_mpc/src/FullIkBufferedReference.cpp
```

It reuses the exported `full_ik_solver_core` library instead of duplicating IK code.

Inputs:

- Latest Pico command snapshot.
- Current seed state.
- External timing configuration from `.info`.

Outputs:

- Dense time-indexed IK samples:

```text
time, q_ref, dq_ref, base_ref, valid, status
```

Main API:

```text
pushPicoCommand(snapshot)
sampleTrajectory(init_time, horizon, dt)
latestStatus()
```

Thread policy:

- Runs at `ik_reference.ik_solver_hz`, normally 100 Hz.
- Self-integrates internally.
- Commits only valid IK candidates.
- On failure, holds the last valid sample and marks status.
- Maintains a bounded ring buffer with duration from `.info`.

### Reference Manager Layer

The MPC reference manager lives in `ik_wb_mpc` as a new class beside the current TF-based reference manager:

```text
IkBufferedReferenceManager
```

Responsibilities:

- Sample `FullIkBufferedReference` over the MPC horizon.
- Integrate joystick base velocity into a base target trajectory.
- Build `TargetTrajectories` from sampled q/dq.
- Force all-stance mode schedule for the full horizon.
- Update the swing planner with the all-stance schedule.

All-stance rule:

```text
modeSchedule = {STANCE, STANCE, STANCE}
eventTimes = {initTime - padding, initTime, finalTime + padding}
```

This avoids touchdown-time errors and keeps the dummy rollout in the wheeled-contact validation regime.

### MPC Layer

The sliding-contact OCP is a sibling implementation beside the current WB MPC interface:

```text
humanoid_wb_mpc::WBMpcSlidingContactInterface
```

It must not modify the existing `WBMpcInterface` behavior.

Responsibilities:

- Reuse existing rigid-body dynamics and common cost factories.
- Build an OCP with a sliding wheeled stance contact constraint.
- Keep dummy rollout compatible with existing OCS2 infrastructure.

Contact approximation:

- Keep vertical contact with wheel height offset.
- Keep roll and pitch flat.
- Release x/y/yaw stance locking.
- Keep contact wrenches, friction, and moment constraints where compatible.

## External Parameters

All external rates and validation constants should be loaded from `.info`, not hard-coded.

Recommended sections:

```text
ik_reference
{
  pico_input_hz        50
  ik_solver_hz         100
  mpc_sample_hz        60
  buffer_duration      2.0
  stale_timeout        0.25
  hold_on_stale        true
}

sliding_wheel_contact
{
  enabled              true
  wheel_height_offset  0.0715
  z_gain               100.0
  roll_pitch_gain      80.0
}
```

The dummy rollout path uses OCS2 time as the master time. Wall time only schedules ROS and worker threads.

## Time Logic

### Dummy Rollout

```text
OCS2 observation time = master controller time
Pico receive wall time = input freshness check only
IK buffer sample time = MPC/OCS2 time
```

### Future MuJoCo

```text
MuJoCo simulation time = plant/controller master time
Wall time = loop scheduling only
```

The reference manager must never sample target trajectories directly by wall time.

## Implementation Steps

1. Export `full_ik_solver_core`.
   - Convert current full IK implementation sources into a reusable library.
   - Keep `full_ik_solver_node` as a thin executable linked against the library.

2. Add `FullIkBufferedReference`.
   - Own the independent IK thread.
   - Own the dense ring buffer.
   - Provide sample APIs for MPC reference construction.

3. Add `IkBufferedReferenceManager`.
   - Force all-stance gait schedule.
   - Sample the IK buffer over the horizon.
   - Produce `TargetTrajectories`.

4. Add `WBMpcSlidingContactInterface`.
   - Sibling to current `WBMpcInterface`.
   - Reuse existing model, dynamics, cost, and initializer classes.
   - Replace stance contact equality with sliding-wheel stance constraint.

5. Add dummy validation node/launch.
   - Use the new interface and buffered reference manager.
   - Use wheel-G1 description for visualization.
   - Keep existing launch files unchanged.

## Validation

Build:

```text
colcon build --packages-select full_ik_solver ik_wb_mpc humanoid_wb_mpc humanoid_wb_mpc_ros2
```

Runtime checks:

- Dummy rollout starts without touchdown schedule exceptions.
- Mode schedule remains all stance.
- IK buffer produces valid dense q/dq samples.
- Reference manager produces nonempty target trajectories.
- Sliding contact OCP rolls out without zero-velocity foot lock fighting wheel motion.
- Existing WB MPC and full IK launch paths still build.
