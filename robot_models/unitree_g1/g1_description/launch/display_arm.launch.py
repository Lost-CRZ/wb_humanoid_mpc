import os

import launch
import launch_ros
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    del args, kwargs

    pkg_share = launch_ros.substitutions.FindPackageShare(
        package="g1_description"
    ).find("g1_description")
    side = LaunchConfiguration("side").perform(context).strip().lower()
    if side not in ("left", "right"):
        raise RuntimeError("side must be 'left' or 'right'")

    model_path = LaunchConfiguration("model").perform(context).strip()
    if not model_path:
        model_path = os.path.join(pkg_share, f"urdf/g1_{side}_arm.urdf")

    robot_state_publisher_node = launch_ros.actions.Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": Command(["xacro ", model_path])}],
    )
    joint_state_publisher_node = launch_ros.actions.Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        condition=launch.conditions.UnlessCondition(LaunchConfiguration("gui")),
    )
    joint_state_publisher_gui_node = launch_ros.actions.Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        condition=launch.conditions.IfCondition(LaunchConfiguration("gui")),
    )
    world_to_root_tf_node = launch_ros.actions.Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"world_to_g1_{side}_arm_root_tf",
        arguments=[
            "--x",
            "0",
            "--y",
            "0",
            "--z",
            "0",
            "--roll",
            "0",
            "--pitch",
            "0",
            "--yaw",
            "0",
            "--frame-id",
            LaunchConfiguration("world_frame"),
            "--child-frame-id",
            LaunchConfiguration("root_frame"),
        ],
    )
    rviz_node = launch_ros.actions.Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", LaunchConfiguration("rvizconfig")],
    )

    return [
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        world_to_root_tf_node,
        robot_state_publisher_node,
        rviz_node,
    ]


def generate_launch_description():
    pkg_share = launch_ros.substitutions.FindPackageShare(
        package="g1_description"
    ).find("g1_description")
    default_rviz_config_path = os.path.join(pkg_share, "rviz/g1_arm.rviz")

    return launch.LaunchDescription(
        [
            DeclareLaunchArgument(
                name="side",
                default_value="left",
                description="Arm side to display: left or right",
            ),
            DeclareLaunchArgument(
                name="gui",
                default_value="True",
                description="Flag to enable joint_state_publisher_gui",
            ),
            DeclareLaunchArgument(
                name="model",
                default_value="",
                description="Absolute path to robot urdf file. Empty selects side.",
            ),
            DeclareLaunchArgument(
                name="rvizconfig",
                default_value=default_rviz_config_path,
                description="Absolute path to rviz config file",
            ),
            DeclareLaunchArgument(
                name="world_frame",
                default_value="world",
                description="World frame for the static root transform",
            ),
            DeclareLaunchArgument(
                name="root_frame",
                default_value="torso_link",
                description="Arm model root frame attached to world",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
