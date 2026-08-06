import os

from ament_index_python.packages import get_package_share_directory

import launch
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    g1_wb_mpc_dir = get_package_share_directory("g1_wb_mpc")
    wheel_g1_description_dir = get_package_share_directory("wheel_g1_description")
    common_ros2_dir = get_package_share_directory("humanoid_common_mpc_ros2")
    common_mpc_dir = get_package_share_directory("humanoid_common_mpc")
    full_ik_solver_dir = get_package_share_directory("full_ik_solver")
    ulh_robot_backend_dir = get_package_share_directory("ulh_robot_backend")
    ubuntu_terminal_script = os.path.join(g1_wb_mpc_dir, "launch/ubuntu_gnome_terminal.bash")

    ld = launch.LaunchDescription()

    ld.add_action(DeclareLaunchArgument("robot_name", default_value="g1"))
    ld.add_action(
        DeclareLaunchArgument(
            "config_name",
            default_value=os.path.join(g1_wb_mpc_dir, "config/mpc/task_full_ik_sliding_wheel.info"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "target_command_file",
            default_value=os.path.join(g1_wb_mpc_dir, "config/command/reference.info"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "target_gait_file",
            default_value=os.path.join(common_mpc_dir, "config/command/gait.info"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "mpc_input_mode",
            default_value="sliding_wheel",
            description="Sliding MPC input interpretation: 'sliding_wheel' reconstructs planar force from commanded acceleration; 'free_wrench' keeps the legacy free horizontal wrench input.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "description_name",
            default_value=os.path.join(wheel_g1_description_dir, "urdf/wheel_g1.urdf"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "full_ik_config_file",
            default_value=os.path.join(full_ik_solver_dir, "config/full_ik_solver.yaml"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "rvizconfig",
            default_value=os.path.join(common_ros2_dir, "rviz/humanoid.rviz"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Launch RViz. Set false for headless smoke tests.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use /clock. Set true for the integrated MuJoCo path because its visualization TF is stamped with simulation time.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "publish_default_ik_targets",
            default_value="false",
            description="Publish fixed world-frame hand-target TFs when Pico is not providing targets.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "pico_target_fallback_enabled",
            default_value="false",
            description="Inject fixed hand targets directly into full IK when Pico target TFs are unavailable.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "launch_pico",
            default_value="true",
            description="Launch the Pico TF broadcaster as the default IK target source.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "launch_pico_terminal",
            default_value="true",
            description="Launch the Pico TF broadcaster in a separate GNOME Terminal window.",
        )
    )
    ld.add_action(DeclareLaunchArgument("pico_terminal_title", default_value="Pico TF Broadcaster"))
    ld.add_action(DeclareLaunchArgument("pico_start_service", default_value="false"))
    ld.add_action(DeclareLaunchArgument("pico_publish_rate", default_value="60.0"))
    ld.add_action(DeclareLaunchArgument("pico_publish_tf", default_value=""))
    ld.add_action(DeclareLaunchArgument("pico_publish_joystick", default_value=""))
    ld.add_action(DeclareLaunchArgument("pico_publish_button_events", default_value=""))
    ld.add_action(DeclareLaunchArgument("pico_vx_scale", default_value="0.35"))
    ld.add_action(DeclareLaunchArgument("pico_vy_scale", default_value="0.35"))
    ld.add_action(DeclareLaunchArgument("pico_height_scale", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("pico_yaw_scale", default_value="0.8"))
    ld.add_action(DeclareLaunchArgument("pico_velocity_deadband", default_value="0.08"))
    ld.add_action(DeclareLaunchArgument("pico_velocity_stale_timeout_s", default_value="0.4"))
    ld.add_action(
        DeclareLaunchArgument(
            "ik_reference_time_source",
            default_value="auto",
            description="Reference buffer time source: auto, ros_clock, or mujoco_observation.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "print_pico_in_mpc_terminal",
            default_value="false",
            description="Print Pico command monitor lines from the MPC node terminal. Prefer the standalone pico command monitor.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "launch_pico_monitor",
            default_value="true",
            description="Launch the standalone Pico command monitor node in this launch output.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "launch_pico_monitor_terminal",
            default_value="true",
            description="Launch the standalone Pico command monitor in a separate GNOME Terminal window.",
        )
    )
    ld.add_action(DeclareLaunchArgument("pico_monitor_terminal_title", default_value="Pico Command Monitor"))
    ld.add_action(DeclareLaunchArgument("pico_monitor_health_period", default_value="1.0"))
    ld.add_action(
        DeclareLaunchArgument(
            "dummy_start_delay",
            default_value="8.0",
            description="Delay dummy sim startup so the MPC reset service and policy publisher are ready first.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "dummy_use_rollout_dynamics",
            default_value="false",
            description="When true, dummy sim self-integrates OCS2 dynamics. Default false samples the planned policy state to avoid zero-command drift.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco",
            default_value="false",
            description="Run the full-IK sliding MPC node with the shared-memory ULH MuJoCo backend instead of the dummy sim.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco_model_path",
            default_value=os.path.join(wheel_g1_description_dir, "mujoco/wheel_g1.xml"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco_pd_config_path",
            default_value=os.path.join(ulh_robot_backend_dir, "config/g1_mpc_mujoco_pd.yaml"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco_monitor_config_path",
            default_value=os.path.join(ulh_robot_backend_dir, "config/monitor.yaml"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco_qp_config_path",
            default_value=os.path.join(ulh_robot_backend_dir, "config/controller.yaml"),
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco_model_info_path",
            default_value=os.path.join(ulh_robot_backend_dir, "config/wheel_g1_model_info.yaml"),
        )
    )
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_physics_rate_hz", default_value="2000.0"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_control_rate_hz", default_value="500.0"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_mpc_rate_hz", default_value="50.0"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_visualizer_rate_hz", default_value="150.0"))
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco_mpc_trajectory_visualization",
            default_value="true",
            description="Publish MPC planned trajectory markers and terminal-state TFs from the integrated MuJoCo node.",
        )
    )
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_mpc_trajectory_visualization_rate_hz", default_value="20.0"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_runtime_rate_scale", default_value="1.0"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_policy_lookahead_s", default_value="0.005"))
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco_initialize_qpos_from_pd_defaults",
            default_value="true",
            description="Initialize MuJoCo hinge qpos from the PD default posture before publishing the first observation.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco_enable_mpc_command",
            default_value="true",
            description="When false, keep the MuJoCo backend default desired q/dq instead of writing MPC policy q/dq.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "ulh_mujoco_enable_feedforward",
            default_value="true",
            description="When false, write zero feedforward torque so MuJoCo applies PD only.",
        )
    )
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_joint_states_topic", default_value="joint_states"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_world_frame", default_value="world"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_base_frame", default_value="pelvis"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_left_contact_frame", default_value="foot_l_contact"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_right_contact_frame", default_value="foot_r_contact"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_left_wheel_local_frame", default_value="left_ulh_attach_link"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_right_wheel_local_frame", default_value="right_ulh_attach_link"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_wheel_cmd_zero_gate", default_value="true"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_wheel_cmd_zero_gate_threshold", default_value="0.02"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_contact_velocity_servo", default_value="true"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_contact_velocity_servo_xy_kp", default_value="12.0"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_contact_velocity_servo_yaw_kp", default_value="0.8"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_contact_velocity_servo_max_xy_speed", default_value="0.50"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_contact_velocity_servo_max_yaw_rate", default_value="0.60"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_contact_velocity_servo_deadband_xy", default_value="0.003"))
    ld.add_action(DeclareLaunchArgument("ulh_mujoco_contact_velocity_servo_deadband_yaw", default_value="0.01"))
    ld.add_action(DeclareLaunchArgument("launch_torque_margin_monitor", default_value="true"))
    ld.add_action(DeclareLaunchArgument("launch_torque_margin_monitor_terminal", default_value="true"))
    ld.add_action(DeclareLaunchArgument("torque_margin_monitor_terminal_title", default_value="Torque Margin Monitor"))
    ld.add_action(DeclareLaunchArgument("torque_margin_monitor_top_n", default_value="8"))
    ld.add_action(DeclareLaunchArgument("torque_margin_monitor_print_rate", default_value="5.0"))

    launch_pico_in_terminal = IfCondition(
        PythonExpression(
            [
                "'",
                LaunchConfiguration("launch_pico"),
                "'.lower() == 'true' and '",
                LaunchConfiguration("launch_pico_terminal"),
                "'.lower() == 'true'",
            ]
        )
    )
    launch_pico_in_output = IfCondition(
        PythonExpression(
            [
                "'",
                LaunchConfiguration("launch_pico"),
                "'.lower() == 'true' and '",
                LaunchConfiguration("launch_pico_terminal"),
                "'.lower() != 'true'",
            ]
        )
    )

    launch_pico_monitor_in_terminal = IfCondition(
        PythonExpression(
            [
                "'",
                LaunchConfiguration("launch_pico_monitor"),
                "'.lower() == 'true' and '",
                LaunchConfiguration("launch_pico_monitor_terminal"),
                "'.lower() == 'true'",
            ]
        )
    )
    launch_pico_monitor_in_output = IfCondition(
        PythonExpression(
            [
                "'",
                LaunchConfiguration("launch_pico_monitor"),
                "'.lower() == 'true' and '",
                LaunchConfiguration("launch_pico_monitor_terminal"),
                "'.lower() != 'true'",
            ]
        )
    )
    launch_torque_monitor_in_terminal = IfCondition(
        PythonExpression(
            [
                "'",
                LaunchConfiguration("ulh_mujoco"),
                "'.lower() == 'true' and '",
                LaunchConfiguration("launch_torque_margin_monitor"),
                "'.lower() == 'true' and '",
                LaunchConfiguration("launch_torque_margin_monitor_terminal"),
                "'.lower() == 'true'",
            ]
        )
    )
    launch_torque_monitor_in_output = IfCondition(
        PythonExpression(
            [
                "'",
                LaunchConfiguration("ulh_mujoco"),
                "'.lower() == 'true' and '",
                LaunchConfiguration("launch_torque_margin_monitor"),
                "'.lower() == 'true' and '",
                LaunchConfiguration("launch_torque_margin_monitor_terminal"),
                "'.lower() != 'true'",
            ]
        )
    )

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("pico_tf_broadcaster"),
                    "launch",
                    "pico_tf_broadcaster.launch.py",
                ])
            ),
            condition=launch_pico_in_output,
            launch_arguments={
                "parent_frame": "world",
                "reference_frame": "",
                "publish_rate": LaunchConfiguration("pico_publish_rate"),
                "publish_tf": LaunchConfiguration("pico_publish_tf"),
                "publish_joystick": LaunchConfiguration("pico_publish_joystick"),
                "publish_button_events": LaunchConfiguration("pico_publish_button_events"),
                "start_service": LaunchConfiguration("pico_start_service"),
                "broadcast_headset": "true",
                "broadcast_controllers": "true",
            }.items(),
        )
    )
    ld.add_action(
        ExecuteProcess(
            cmd=[
                "bash",
                ubuntu_terminal_script,
                LaunchConfiguration("pico_terminal_title"),
                "bash",
                "-lc",
                [
                    "source /opt/ros/jazzy/setup.bash && "
                    "source /wb_humanoid_mpc_ws/install/local_setup.bash && "
                    "ros2 launch pico_tf_broadcaster pico_tf_broadcaster.launch.py "
                    "parent_frame:=world publish_rate:=",
                    LaunchConfiguration("pico_publish_rate"),
                    " start_service:=",
                    LaunchConfiguration("pico_start_service"),
                    PythonExpression([
                        "'' if '",
                        LaunchConfiguration("pico_publish_tf"),
                        "' == '' else ' publish_tf:=",
                        LaunchConfiguration("pico_publish_tf"),
                        "'",
                    ]),
                    PythonExpression([
                        "'' if '",
                        LaunchConfiguration("pico_publish_joystick"),
                        "' == '' else ' publish_joystick:=",
                        LaunchConfiguration("pico_publish_joystick"),
                        "'",
                    ]),
                    PythonExpression([
                        "'' if '",
                        LaunchConfiguration("pico_publish_button_events"),
                        "' == '' else ' publish_button_events:=",
                        LaunchConfiguration("pico_publish_button_events"),
                        "'",
                    ]),
                    " broadcast_headset:=true broadcast_controllers:=true; "
                    "echo; echo '[pico terminal] process exited, shell kept open'; exec bash",
                ],
            ],
            output="screen",
            condition=launch_pico_in_terminal,
        )
    )
    ld.add_action(
        Node(
            package="humanoid_wb_mpc_ros2",
            executable="humanoid_wb_mpc_full_ik_sliding_sqp_node",
            name="humanoid_wb_mpc_full_ik_sliding_sqp_node",
            output="screen",
            parameters=[
                LaunchConfiguration("full_ik_config_file"),
                {
                    "pico_velocity.scale.vx": ParameterValue(LaunchConfiguration("pico_vx_scale"), value_type=float),
                    "pico_velocity.scale.vy": ParameterValue(LaunchConfiguration("pico_vy_scale"), value_type=float),
                    "pico_velocity.scale.height": ParameterValue(LaunchConfiguration("pico_height_scale"), value_type=float),
                    "pico_velocity.scale.yaw": ParameterValue(LaunchConfiguration("pico_yaw_scale"), value_type=float),
                    "pico_velocity.deadband": ParameterValue(LaunchConfiguration("pico_velocity_deadband"), value_type=float),
                    "pico_velocity.stale_timeout_s": ParameterValue(LaunchConfiguration("pico_velocity_stale_timeout_s"), value_type=float),
                    "pico_target_fallback.enabled": ParameterValue(
                        LaunchConfiguration("pico_target_fallback_enabled"), value_type=bool
                    ),
                    "ik_reference.time_source": LaunchConfiguration("ik_reference_time_source"),
                    "mpc_input_mode": LaunchConfiguration("mpc_input_mode"),
                    "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                    "pico_monitor.enabled": ParameterValue(LaunchConfiguration("print_pico_in_mpc_terminal"), value_type=bool),
                    "robot.full_urdf_path": LaunchConfiguration("description_name"),
                    "ulh_mujoco.enabled": ParameterValue(LaunchConfiguration("ulh_mujoco"), value_type=bool),
                    "ulh_mujoco.model_path": LaunchConfiguration("ulh_mujoco_model_path"),
                    "ulh_mujoco.pd_config_path": LaunchConfiguration("ulh_mujoco_pd_config_path"),
                    "ulh_mujoco.monitor_config_path": LaunchConfiguration("ulh_mujoco_monitor_config_path"),
                    "ulh_mujoco.qp_config_path": LaunchConfiguration("ulh_mujoco_qp_config_path"),
                    "ulh_mujoco.model_info_path": LaunchConfiguration("ulh_mujoco_model_info_path"),
                    "ulh_mujoco.physics_rate_hz": ParameterValue(LaunchConfiguration("ulh_mujoco_physics_rate_hz"), value_type=float),
                    "ulh_mujoco.control_rate_hz": ParameterValue(LaunchConfiguration("ulh_mujoco_control_rate_hz"), value_type=float),
                    "ulh_mujoco.mpc_rate_hz": ParameterValue(LaunchConfiguration("ulh_mujoco_mpc_rate_hz"), value_type=float),
                    "ulh_mujoco.visualizer_rate_hz": ParameterValue(LaunchConfiguration("ulh_mujoco_visualizer_rate_hz"), value_type=float),
                    "ulh_mujoco.mpc_trajectory_visualization.enabled": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_mpc_trajectory_visualization"), value_type=bool
                    ),
                    "ulh_mujoco.mpc_trajectory_visualization.rate_hz": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_mpc_trajectory_visualization_rate_hz"), value_type=float
                    ),
                    "ulh_mujoco.runtime_rate_scale": ParameterValue(LaunchConfiguration("ulh_mujoco_runtime_rate_scale"), value_type=float),
                    "ulh_mujoco.policy_lookahead_s": ParameterValue(LaunchConfiguration("ulh_mujoco_policy_lookahead_s"), value_type=float),
                    "ulh_mujoco.initialize_qpos_from_pd_defaults": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_initialize_qpos_from_pd_defaults"), value_type=bool
                    ),
                    "ulh_mujoco.enable_mpc_command": ParameterValue(LaunchConfiguration("ulh_mujoco_enable_mpc_command"), value_type=bool),
                    "ulh_mujoco.enable_feedforward": ParameterValue(LaunchConfiguration("ulh_mujoco_enable_feedforward"), value_type=bool),
                    "ulh_mujoco.joint_states_topic": LaunchConfiguration("ulh_mujoco_joint_states_topic"),
                    "ulh_mujoco.world_frame": LaunchConfiguration("ulh_mujoco_world_frame"),
                    "ulh_mujoco.base_frame": LaunchConfiguration("ulh_mujoco_base_frame"),
                    "ulh_mujoco.left_contact_frame": LaunchConfiguration("ulh_mujoco_left_contact_frame"),
                    "ulh_mujoco.right_contact_frame": LaunchConfiguration("ulh_mujoco_right_contact_frame"),
                    "ulh_mujoco.left_wheel_local_frame": LaunchConfiguration("ulh_mujoco_left_wheel_local_frame"),
                    "ulh_mujoco.right_wheel_local_frame": LaunchConfiguration("ulh_mujoco_right_wheel_local_frame"),
                    "ulh_mujoco.wheel_cmd_zero_gate.enabled": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_wheel_cmd_zero_gate"), value_type=bool
                    ),
                    "ulh_mujoco.wheel_cmd_zero_gate.command_norm_threshold": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_wheel_cmd_zero_gate_threshold"), value_type=float
                    ),
                    "ulh_mujoco.contact_velocity_servo.enabled": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_contact_velocity_servo"), value_type=bool
                    ),
                    "ulh_mujoco.contact_velocity_servo.xy_kp": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_contact_velocity_servo_xy_kp"), value_type=float
                    ),
                    "ulh_mujoco.contact_velocity_servo.yaw_kp": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_contact_velocity_servo_yaw_kp"), value_type=float
                    ),
                    "ulh_mujoco.contact_velocity_servo.max_xy_speed": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_contact_velocity_servo_max_xy_speed"), value_type=float
                    ),
                    "ulh_mujoco.contact_velocity_servo.max_yaw_rate": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_contact_velocity_servo_max_yaw_rate"), value_type=float
                    ),
                    "ulh_mujoco.contact_velocity_servo.deadband_xy": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_contact_velocity_servo_deadband_xy"), value_type=float
                    ),
                    "ulh_mujoco.contact_velocity_servo.deadband_yaw": ParameterValue(
                        LaunchConfiguration("ulh_mujoco_contact_velocity_servo_deadband_yaw"), value_type=float
                    ),
                },
            ],
            arguments=[
                LaunchConfiguration("robot_name"),
                LaunchConfiguration("config_name"),
                LaunchConfiguration("target_command_file"),
                LaunchConfiguration("description_name"),
                LaunchConfiguration("target_gait_file"),
            ],
        )
    )
    ld.add_action(
        Node(
            package="humanoid_wb_mpc_ros2",
            executable="pico_command_monitor_node",
            name="pico_command_monitor",
            output="screen",
            condition=launch_pico_monitor_in_output,
            parameters=[
                {
                    "joy_topic": "/pico/buttons",
                    "print_health_period": ParameterValue(
                        LaunchConfiguration("pico_monitor_health_period"), value_type=float
                    ),
                    "pico_velocity.scale.vx": ParameterValue(LaunchConfiguration("pico_vx_scale"), value_type=float),
                    "pico_velocity.scale.vy": ParameterValue(LaunchConfiguration("pico_vy_scale"), value_type=float),
                    "pico_velocity.scale.height": ParameterValue(LaunchConfiguration("pico_height_scale"), value_type=float),
                    "pico_velocity.scale.yaw": ParameterValue(LaunchConfiguration("pico_yaw_scale"), value_type=float),
                    "pico_velocity.deadband": ParameterValue(LaunchConfiguration("pico_velocity_deadband"), value_type=float),
                },
            ],
        )
    )
    ld.add_action(
        ExecuteProcess(
            cmd=[
                "bash",
                ubuntu_terminal_script,
                LaunchConfiguration("pico_monitor_terminal_title"),
                "bash",
                "-lc",
                [
                    "source /opt/ros/jazzy/setup.bash && "
                    "source /wb_humanoid_mpc_ws/install/local_setup.bash && "
                    "ros2 run humanoid_wb_mpc_ros2 pico_command_monitor_node --ros-args "
                    "-r __node:=pico_command_monitor "
                    "-p joy_topic:=/pico/buttons "
                    "-p print_health_period:=",
                    LaunchConfiguration("pico_monitor_health_period"),
                    " -p pico_velocity.scale.vx:=",
                    LaunchConfiguration("pico_vx_scale"),
                    " -p pico_velocity.scale.vy:=",
                    LaunchConfiguration("pico_vy_scale"),
                    " -p pico_velocity.scale.height:=",
                    LaunchConfiguration("pico_height_scale"),
                    " -p pico_velocity.scale.yaw:=",
                    LaunchConfiguration("pico_yaw_scale"),
                    " -p pico_velocity.deadband:=",
                    LaunchConfiguration("pico_velocity_deadband"),
                    "; echo; echo '[pico monitor terminal] process exited, shell kept open'; exec bash",
                ],
            ],
            output="screen",
            condition=launch_pico_monitor_in_terminal,
        )
    )
    ld.add_action(
        Node(
            package="ulh_robot_backend",
            executable="ulh_torque_margin_monitor_node",
            name="ulh_torque_margin_monitor",
            output="screen",
            condition=launch_torque_monitor_in_output,
            parameters=[
                {
                    "top_n": ParameterValue(LaunchConfiguration("torque_margin_monitor_top_n"), value_type=int),
                    "print_rate_hz": ParameterValue(LaunchConfiguration("torque_margin_monitor_print_rate"), value_type=float),
                },
            ],
        )
    )
    ld.add_action(
        ExecuteProcess(
            cmd=[
                "bash",
                ubuntu_terminal_script,
                LaunchConfiguration("torque_margin_monitor_terminal_title"),
                "bash",
                "-lc",
                [
                    "source /opt/ros/jazzy/setup.bash && "
                    "source /wb_humanoid_mpc_ws/install/local_setup.bash && "
                    "ros2 run ulh_robot_backend ulh_torque_margin_monitor_node --ros-args "
                    "-r __node:=ulh_torque_margin_monitor "
                    "-p top_n:=",
                    LaunchConfiguration("torque_margin_monitor_top_n"),
                    " -p print_rate_hz:=",
                    LaunchConfiguration("torque_margin_monitor_print_rate"),
                    "; echo; echo '[torque monitor terminal] process exited, shell kept open'; exec bash",
                ],
            ],
            output="screen",
            condition=launch_torque_monitor_in_terminal,
        )
    )
    ld.add_action(
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="left_hand_target_tf",
            condition=IfCondition(LaunchConfiguration("publish_default_ik_targets")),
            arguments=[
                "--x",
                "0.25",
                "--y",
                "0.25",
                "--z",
                "0.95",
                "--roll",
                "0.0",
                "--pitch",
                "0.0",
                "--yaw",
                "0.0",
                "--frame-id",
                "world",
                "--child-frame-id",
                "g1_left_hand_target",
            ],
        )
    )
    ld.add_action(
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="right_hand_target_tf",
            condition=IfCondition(LaunchConfiguration("publish_default_ik_targets")),
            arguments=[
                "--x",
                "0.25",
                "--y",
                "-0.25",
                "--z",
                "0.95",
                "--roll",
                "0.0",
                "--pitch",
                "0.0",
                "--yaw",
                "0.0",
                "--frame-id",
                "world",
                "--child-frame-id",
                "g1_right_hand_target",
            ],
        )
    )
    ld.add_action(
        TimerAction(
            period=LaunchConfiguration("dummy_start_delay"),
            condition=UnlessCondition(LaunchConfiguration("ulh_mujoco")),
            actions=[
                Node(
                    package="humanoid_wb_mpc_ros2",
                    executable="humanoid_wb_mpc_dummy_sim_node",
                    name="humanoid_wb_mpc_dummy_sim_node",
                    parameters=[
                        {
                            "mpc_input_mode": LaunchConfiguration("mpc_input_mode"),
                            "dummy.use_rollout_dynamics": ParameterValue(
                                LaunchConfiguration("dummy_use_rollout_dynamics"), value_type=bool
                            ),
                        }
                    ],
                    arguments=[
                        LaunchConfiguration("robot_name"),
                        LaunchConfiguration("config_name"),
                        LaunchConfiguration("target_command_file"),
                        LaunchConfiguration("description_name"),
                        LaunchConfiguration("target_gait_file"),
                    ],
                )
            ],
        )
    )
    ld.add_action(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {
                    "robot_description": Command(["xacro ", LaunchConfiguration("description_name")]),
                    "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                    "publish_frequency": 180.0,
                }
            ],
        )
    )
    ld.add_action(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="terminal_robot_state_publisher",
            parameters=[
                {
                    "robot_description": Command(["xacro ", LaunchConfiguration("description_name")]),
                    "frame_prefix": "terminal_state/",
                    "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                    "publish_frequency": 180.0,
                }
            ],
            remappings=[("/joint_states", "/terminal_state/joint_states")],
        )
    )
    ld.add_action(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="target_robot_state_publisher",
            parameters=[
                {
                    "robot_description": Command(["xacro ", LaunchConfiguration("description_name")]),
                    "frame_prefix": "terminal_target/",
                    "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                    "publish_frequency": 180.0,
                }
            ],
            remappings=[("/joint_states", "/terminal_target/joint_states")],
        )
    )
    ld.add_action(
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            condition=IfCondition(LaunchConfiguration("launch_rviz")),
            parameters=[{"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}],
            arguments=["-d", LaunchConfiguration("rvizconfig")],
        )
    )

    return ld
