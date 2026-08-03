from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = LaunchConfiguration("config_file")
    launch_pico = LaunchConfiguration("launch_pico")
    use_rviz = LaunchConfiguration("use_rviz")

    default_config = PathJoinSubstitution(
        [FindPackageShare("full_ik_solver"), "config", "full_ik_solver.yaml"]
    )
    full_g1_urdf = PathJoinSubstitution(
        [FindPackageShare("g1_description"), "urdf", "g1_29dof.urdf"]
    )
    left_arm_urdf = PathJoinSubstitution(
        [FindPackageShare("g1_description"), "urdf", "g1_left_arm.urdf"]
    )
    right_arm_urdf = PathJoinSubstitution(
        [FindPackageShare("g1_description"), "urdf", "g1_right_arm.urdf"]
    )
    left_leg_urdf = PathJoinSubstitution(
        [FindPackageShare("g1_description"), "urdf", "g1_left_leg.urdf"]
    )
    right_leg_urdf = PathJoinSubstitution(
        [FindPackageShare("g1_description"), "urdf", "g1_right_leg.urdf"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("full_ik_solver"), "rviz", "full_ik_solver.rviz"]
    )

    pico_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("pico_tf_broadcaster"), "launch", "pico_tf_broadcaster.launch.py"]
            )
        ),
        condition=IfCondition(launch_pico),
    )

    full_ik_node = Node(
        package="full_ik_solver",
        executable="full_ik_solver_node",
        name="full_ik_solver",
        output="screen",
        parameters=[
            config_file,
            {
                "robot.full_urdf_path": full_g1_urdf,
                "robot.left_arm_urdf_path": left_arm_urdf,
                "robot.right_arm_urdf_path": right_arm_urdf,
                "robot.left_leg_urdf_path": left_leg_urdf,
                "robot.right_leg_urdf_path": right_leg_urdf,
            },
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="full_ik_robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": ParameterValue(Command(["cat ", full_g1_urdf]), value_type=str),
                "frame_prefix": "",
            }
        ],
        condition=IfCondition(use_rviz),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="full_ik_rviz",
        arguments=["-d", rviz_config],
        output="screen",
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_config),
            DeclareLaunchArgument("launch_pico", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            pico_launch,
            full_ik_node,
            robot_state_publisher,
            rviz,
        ]
    )
