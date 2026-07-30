from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    side = LaunchConfiguration("side")
    arm_urdf = [
        FindPackageShare("g1_description"),
        "/urdf/g1_",
        side,
        "_arm.urdf",
    ]
    ee_frame = [side, "_wrist_yaw_link"]
    tf_target_frame = ["g1_", side, "_hand_target"]
    rviz_config = PathJoinSubstitution([
        FindPackageShare("placo_arm_ik"),
        "rviz",
        "placo_arm_ik.rviz",
    ])
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription([
        DeclareLaunchArgument("side", default_value="left"),
        DeclareLaunchArgument("world_frame", default_value="world"),
        DeclareLaunchArgument("base_frame", default_value="torso_link"),
        DeclareLaunchArgument("target_source", default_value="interactive_marker"),
        DeclareLaunchArgument("tf_target_frame", default_value=tf_target_frame),
        DeclareLaunchArgument(
            "params_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("placo_arm_ik"),
                "config",
                "placo_arm_ik.yaml",
            ])),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="world_to_g1_arm_base_tf",
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0",
                "--roll", "0",
                "--pitch", "0",
                "--yaw", "0",
                "--frame-id", LaunchConfiguration("world_frame"),
                "--child-frame-id", LaunchConfiguration("base_frame"),
            ],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="placo_arm_robot_state_publisher",
            parameters=[{
                "robot_description": Command(["xacro ", *arm_urdf]),
            }],
        ),
        Node(
            package="placo_arm_ik",
            executable="placo_arm_ik_node",
            name="placo_arm_ik",
            output="screen",
            parameters=[params_file, {
                "robot.side": side,
                "robot.urdf_path": arm_urdf,
                "robot.base_frame": LaunchConfiguration("base_frame"),
                "robot.ee_frame": ee_frame,
                "target.source": LaunchConfiguration("target_source"),
                "target.tf_frame": LaunchConfiguration("tf_target_frame"),
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
        ),
    ])
