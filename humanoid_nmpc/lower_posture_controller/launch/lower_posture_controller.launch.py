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
    use_tf_poses = LaunchConfiguration("use_tf_poses")
    launch_pico = LaunchConfiguration("launch_pico")
    use_rviz = LaunchConfiguration("use_rviz")
    publish_static_base_tf = LaunchConfiguration("publish_static_base_tf")
    static_base_z = LaunchConfiguration("static_base_z")

    default_config = PathJoinSubstitution(
        [FindPackageShare("lower_posture_controller"), "config", "lower_posture_controller.yaml"]
    )
    full_g1_urdf = PathJoinSubstitution(
        [FindPackageShare("g1_description"), "urdf", "g1_29dof.urdf"]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("lower_posture_controller"), "rviz", "lower_posture_controller.rviz"]
    )

    pico_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("pico_tf_broadcaster"), "launch", "pico_tf_broadcaster.launch.py"]
            )
        ),
        condition=IfCondition(launch_pico),
    )

    controller_node = Node(
        package="lower_posture_controller",
        executable="lower_posture_controller_node",
        name="lower_posture_controller",
        output="screen",
        parameters=[
            config_file,
            {
                "robot.urdf_path": full_g1_urdf,
                "input.use_tf_poses": use_tf_poses,
            },
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="lower_posture_robot_state_publisher",
        output="screen",
        parameters=[
            {
                "robot_description": ParameterValue(Command(["cat ", full_g1_urdf]), value_type=str),
                "frame_prefix": "",
            }
        ],
        condition=IfCondition(use_rviz),
    )

    static_base_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="lower_posture_world_to_pelvis_tf",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", static_base_z,
            "--roll", "0.0",
            "--pitch", "0.0",
            "--yaw", "0.0",
            "--frame-id", "world",
            "--child-frame-id", "pelvis",
        ],
        condition=IfCondition(publish_static_base_tf),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="lower_posture_rviz",
        arguments=["-d", rviz_config],
        output="screen",
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_config),
            DeclareLaunchArgument("use_tf_poses", default_value="false"),
            DeclareLaunchArgument("launch_pico", default_value="true"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("publish_static_base_tf", default_value="false"),
            DeclareLaunchArgument("static_base_z", default_value="0.72"),
            pico_launch,
            controller_node,
            robot_state_publisher,
            static_base_tf,
            rviz,
        ]
    )
