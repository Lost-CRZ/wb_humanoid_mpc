# Full IK + Sliding MPC + Dummy Closed Loop Diagram

This picture is for the current `full_ik_sliding_sqp.launch.py` dummy-loop path.

Legend:

- Solid box: C++ class or internal object.
- Dashed box: ROS2 node or ROS topic.
- Solid arrow: internal C++ caller/access/owned-reference direction.
- Dashed arrow: ROS2 topic or TF stream.
- Circle: worker thread, timer callback, or main runtime loop.

For internal solid arrows, the arrow direction follows the object that calls,
owns, or stores the reference. When an object fills a reference argument owned by
the caller, the arrow still points from caller to callee and the label says
`fills ...&`.

```mermaid
flowchart LR
  classDef rosNode fill:#ffffff,stroke:#555,stroke-width:2px,stroke-dasharray:7 5,color:#111;
  classDef rosTopic fill:#ffffff,stroke:#777,stroke-width:1.5px,stroke-dasharray:4 4,color:#111;
  classDef cppClass fill:#eef7ff,stroke:#1f4f7a,stroke-width:2px,color:#111;
  classDef thread fill:#fff4c7,stroke:#9a6b00,stroke-width:2px,color:#111;
  classDef config fill:#f6f6f6,stroke:#777,stroke-width:1.5px,color:#111;

  picoHw["Pico headset/controllers"]:::config

  subgraph picoNode["ROS2 node: pico_tf_broadcaster"]
    picoTimer(("timer<br/>60 Hz launch<br/>pub /tf 60 Hz<br/>pub /pico/buttons 60 Hz")):::thread
    picoClient["PicoSdkClient"]:::cppClass
    picoRetarget["retarget head-relative<br/>hands/elbows to G1 target TF"]:::cppClass
    picoJoy["Joy packet builder<br/>axes + posture buttons"]:::cppClass
    picoClient --> picoRetarget
    picoClient --> picoJoy
    picoTimer --> picoClient
  end
  class picoNode rosNode

  tfTopic[["/tf<br/>mid360_link -> g1_*_target<br/>pico raw frames"]]:::rosTopic
  joyTopic[["/pico/buttons<br/>sensor_msgs/Joy"]]:::rosTopic
  markerTopic[["/full_ik/pico_target_markers<br/>MarkerArray ~50 Hz"]]:::rosTopic
  jsTopic[["/joint_states<br/>dummy robot state ~60 Hz cap"]]:::rosTopic
  policyTopic[["/g1/mpc_policy<br/>OCS2 policy ~60 Hz"]]:::rosTopic
  obsTopic[["/g1/mpc_observation<br/>dummy observation 80 Hz"]]:::rosTopic
  tfRobotTopic[["/tf<br/>robot base/joint TF<br/>robot_state_publisher 180 Hz"]]:::rosTopic
  terminalJsTopic[["/terminal_state/joint_states<br/>/terminal_target/joint_states<br/>~60 Hz cap"]]:::rosTopic

  picoHw --> picoClient
  picoRetarget -.-> tfTopic
  picoJoy -.-> joyTopic

  subgraph mpcNode["ROS2 node: humanoid_wb_mpc_full_ik_sliding_sqp_node"]
    mpcMain(("main / rclcpp spin<br/>callbacks + timers")):::thread
    bridgeTimer(("FullIkMpcRosInputBridge timer<br/>50 Hz pico_input_hz<br/>pub markers ~50 Hz")):::thread
    ikBufferThread(("FullIkBufferedReference::bufferLoop<br/>50 Hz commit samples")):::thread
    ikSolverThread(("FullIkThreadManager<br/>100 Hz ik_solver_hz")):::thread
    mpcThread(("SqpMpc / MPC_ROS_Interface<br/>60 Hz mpcDesiredFrequency<br/>pub policy ~60 Hz")):::thread

    inputBridge["FullIkMpcRosInputBridge"]:::cppClass
    targetViz["PicoTargetVisualizer"]:::cppClass
    inputMonitor["PicoInputMonitor"]:::cppClass
    buttonRx["PicoButtonReceiver"]:::cppClass
    bufferedRef["FullIkBufferedReference<br/>ring buffer: FullIkReferenceSample"]:::cppClass
    fullIk["FullIkSolver"]:::cppClass
    armGroup["ArmIkGroup<br/>left/right Placo arm IK workers"]:::cppClass
    legPosture["LegPostureSolver<br/>FootTarget posture branch"]:::cppClass
    supportFilter["SupportPolygonFilter<br/>stance contact acceptance"]:::cppClass
    refManager["BufferedIkWbMpcReferenceManager<br/>OCS2 modifyReferences()"]:::cppClass
    swingPlanner["SwingTrajectoryPlanner"]:::cppClass
    gaitSchedule["GaitSchedule<br/>forced all-stance here"]:::cppClass
    slidingInterface["WBMpcSlidingContactInterface<br/>OCP + sliding contact costs"]:::cppClass
    ocp["OptimalControlProblem<br/>costs/constraints/dynamics"]:::cppClass
    sqpMpc["SqpMpc"]:::cppClass
    mpcRos["MPC_ROS_Interface"]:::cppClass

    mpcMain -- "constructs" --> inputBridge
    mpcMain -- "constructs shared_ptr" --> bufferedRef
    mpcMain -- "constructs" --> slidingInterface
    mpcMain -- "constructs shared_ptr" --> refManager
    mpcMain -- "constructs with OCP" --> sqpMpc
    mpcMain -- "constructs with SqpMpc&" --> mpcRos

    bridgeTimer -- "calls snapshotAndPush()" --> inputBridge
    inputBridge -- "owns" --> buttonRx
    inputBridge -- "owns" --> targetViz
    inputBridge -- "owns" --> inputMonitor
    inputBridge -- "stores shared_ptr<br/>calls pushPicoCommand()" --> bufferedRef
    bufferedRef -- "owns<br/>calls setInput()<br/>reads latestOutput()" --> fullIk
    ikBufferThread -- "calls bufferLoop()<br/>fills ring buffer" --> bufferedRef

    ikSolverThread -- "callback calls computeOnce()" --> fullIk
    fullIk -- "owns + calls" --> legPosture
    fullIk -- "owns + calls" --> armGroup
    fullIk -- "owns + calls" --> supportFilter

    refManager -- "stores shared_ptr<br/>calls sampleTrajectory()" --> bufferedRef
    refManager -- "inherits base ownership" --> swingPlanner
    refManager -- "inherits base ownership" --> gaitSchedule
    slidingInterface -- "stores shared_ptr<SwitchedModelReferenceManager>" --> refManager
    slidingInterface -- "builds OCP<br/>costs/constraints keep referenceManager*" --> ocp
    sqpMpc -- "solver calls modifyReferences()<br/>callee fills TargetTrajectories& + ModeSchedule&" --> refManager
    sqpMpc -- "solves over" --> ocp
    mpcThread -- "drives ROS MPC loop" --> mpcRos
    mpcRos -- "wraps/updates" --> sqpMpc
  end
  class mpcNode rosNode

  joyTopic -. "Joy sub" .-> inputBridge
  tfTopic -. "TF lookup<br/>mid360_link -> target for IK<br/>world -> target for visualization" .-> inputBridge
  jsTopic -. "joint seed sub" .-> inputBridge
  targetViz -.-> markerTopic
  obsTopic -. "MPC observation sub" .-> mpcRos
  mpcRos -. "policy pub" .-> policyTopic

  subgraph dummyNode["ROS2 node: humanoid_wb_mpc_dummy_sim_node / g1_mrt"]
    dummyMain(("MRT_ROS_Dummy_Loop::run<br/>80 Hz dummy loop<br/>MPC ref frequency input 60 Hz")):::thread
    dummyLoop["MRT_ROS_Dummy_Loop"]:::cppClass
    mrtRos["MRT_ROS_Interface"]:::cppClass
    rollout["Rollout from WBMpcInterface<br/>OCS2 model rollout"]:::cppClass
    visualizer["HumanoidVisualizer<br/>max publish 60 Hz"]:::cppClass

    dummyMain -- "calls run()" --> dummyLoop
    dummyLoop -- "uses MRT interface" --> mrtRos
    mrtRos -- "stores rollout ptr" --> rollout
    dummyLoop -- "notifies observer<br/>passes obs/policy/command data" --> visualizer
  end
  class dummyNode rosNode

  policyTopic -. "policy sub" .-> mrtRos
  mrtRos -. "observation pub" .-> obsTopic
  visualizer -. "joint state pub" .-> jsTopic
  visualizer -. "terminal state/target pub" .-> terminalJsTopic
  visualizer -. "base TF sendTransform" .-> tfRobotTopic

  subgraph rspNodes["ROS2 nodes: robot_state_publisher x3"]
    rspMain(("publish_frequency<br/>180 Hz each")):::thread
    rspBase["robot_state_publisher"]:::cppClass
    rspTerminal["terminal_robot_state_publisher"]:::cppClass
    rspTarget["target_robot_state_publisher"]:::cppClass
    rspMain -- "runs" --> rspBase
    rspMain -- "runs" --> rspTerminal
    rspMain -- "runs" --> rspTarget
  end
  class rspNodes rosNode

  jsTopic -.-> rspBase
  terminalJsTopic -.-> rspTerminal
  terminalJsTopic -.-> rspTarget
  rspBase -. "robot link TF" .-> tfRobotTopic
  rspTerminal -. "terminal_state/* TF" .-> tfRobotTopic
  rspTarget -. "terminal_target/* TF" .-> tfRobotTopic
```

## Main Runtime Stream

1. `pico_tf_broadcaster` samples Pico data at the launch `pico_publish_rate`, currently `60 Hz`, and publishes retargeted hand target TF plus `/pico/buttons`.
2. `FullIkMpcRosInputBridge` runs at `ik_reference.pico_input_hz = 50 Hz`. It reads `/pico/buttons`, target TFs, and `/joint_states`, then pushes one `FullIkPicoCommand` into `FullIkBufferedReference`.
3. `FullIkSolver` runs internally at `ik_reference.ik_solver_hz = 100 Hz`. It solves leg posture, arm IK, support/contact acceptance, and produces `FullIkOutput`.
4. `FullIkBufferedReference::bufferLoop()` commits accepted solver output into the MPC-time ring buffer at `50 Hz`. The joystick base command is acceleration-limited here before entering the buffer.
5. `BufferedIkWbMpcReferenceManager::modifyReferences()` is called by OCS2 during the MPC solve. It samples the IK buffer at `ik_reference.mpc_sample_hz = 60 Hz`, integrates the base velocity reference, forces all-stance mode, and emits `TargetTrajectories`.
6. `SqpMpc` solves the sliding-contact whole-body OCP at `mpc.mpcDesiredFrequency = 60 Hz` and publishes `/g1/mpc_policy`.
7. `MRT_ROS_Dummy_Loop` runs the dummy rollout at `80 Hz`, subscribes to `/g1/mpc_policy`, publishes `/g1/mpc_observation`, and drives `HumanoidVisualizer`.
8. `HumanoidVisualizer` publishes `/joint_states`, terminal state/target joint states, marker arrays, and base TF with a `60 Hz` max publish cap.
9. The three `robot_state_publisher` nodes consume the visualizer joint-state topics and publish robot link TF at `180 Hz`.

## Important Frame Contract

For Pico-controlled arms, the visible target and the IK target are intentionally split:

```text
RViz visible target:
  T_world_target = T_world_mid360_from_TF * T_mid360_target_from_Pico

Local arm IK target:
  T_torso_target = inv(T_world_torso_from_full_IK_model)
                 * T_world_mid360_from_full_IK_model
                 * T_mid360_target_from_Pico
```

This keeps arm IK anchored to the robot model frame, so robot base motion in dummy/MPC does not leak into the local hand target.
