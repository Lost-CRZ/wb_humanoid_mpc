import os

from ament_index_python.packages import get_package_share_directory

import launch
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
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
    ubuntu_terminal_script = os.path.join(g1_wb_mpc_dir, "launch/ubuntu_gnome_terminal.bash")

    ld = launch.LaunchDescription()

    ld.add_action(DeclareLaunchArgument("robot_name", default_value="g1"))
    ld.add_action(
        DeclareLaunchArgument(
            "config_name",
            default_value=os.path.join(g1_wb_mpc_dir, "config/mpc/task_full_ik_sliding.info"),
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
            "publish_default_ik_targets",
            default_value="false",
            description="Publish fixed world-frame hand-target TFs when Pico is not providing targets.",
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
    ld.add_action(DeclareLaunchArgument("pico_vx_scale", default_value="0.35"))
    ld.add_action(DeclareLaunchArgument("pico_vy_scale", default_value="0.35"))
    ld.add_action(DeclareLaunchArgument("pico_height_scale", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("pico_yaw_scale", default_value="0.8"))
    ld.add_action(DeclareLaunchArgument("pico_velocity_deadband", default_value="0.08"))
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
                    "pico_monitor.enabled": ParameterValue(LaunchConfiguration("print_pico_in_mpc_terminal"), value_type=bool),
                    "robot.full_urdf_path": LaunchConfiguration("description_name"),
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
            actions=[
                Node(
                    package="humanoid_wb_mpc_ros2",
                    executable="humanoid_wb_mpc_dummy_sim_node",
                    name="humanoid_wb_mpc_dummy_sim_node",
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
            arguments=["-d", LaunchConfiguration("rvizconfig")],
        )
    )

    return ld
