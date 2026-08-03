import os

from ament_index_python.packages import get_package_share_directory

import launch
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    g1_wb_mpc_dir = get_package_share_directory("g1_wb_mpc")
    g1_description_dir = get_package_share_directory("g1_description")
    common_ros2_dir = get_package_share_directory("humanoid_common_mpc_ros2")
    common_mpc_dir = get_package_share_directory("humanoid_common_mpc")
    full_ik_solver_dir = get_package_share_directory("full_ik_solver")

    ld = launch.LaunchDescription()

    ld.add_action(DeclareLaunchArgument("robot_name", default_value="g1"))
    ld.add_action(
        DeclareLaunchArgument(
            "config_name",
            default_value=os.path.join(g1_wb_mpc_dir, "config/mpc/task.info"),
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
            default_value=os.path.join(g1_description_dir, "urdf/g1_29dof.urdf"),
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
    ld.add_action(DeclareLaunchArgument("pico_start_service", default_value="false"))
    ld.add_action(DeclareLaunchArgument("pico_publish_rate", default_value="60.0"))
    ld.add_action(DeclareLaunchArgument("pico_vx_scale", default_value="0.35"))
    ld.add_action(DeclareLaunchArgument("pico_vy_scale", default_value="0.35"))
    ld.add_action(DeclareLaunchArgument("pico_height_scale", default_value="0.0"))
    ld.add_action(DeclareLaunchArgument("pico_yaw_scale", default_value="0.8"))
    ld.add_action(DeclareLaunchArgument("pico_velocity_deadband", default_value="0.08"))

    ld.add_action(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare("pico_tf_broadcaster"),
                    "launch",
                    "pico_tf_broadcaster.launch.py",
                ])
            ),
            condition=IfCondition(LaunchConfiguration("launch_pico")),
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
