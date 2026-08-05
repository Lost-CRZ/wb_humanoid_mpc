from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from pathlib import Path


def generate_launch_description():
    rate = LaunchConfiguration('rate')
    bag_name = LaunchConfiguration('bag_name')
    package_source_dir = Path(__file__).resolve().parents[1]

    bag_path = PathJoinSubstitution([
        str(package_source_dir / 'rosbag'),
        bag_name,
    ])
    rviz_config_path = PathJoinSubstitution([
        FindPackageShare('ulh_low_level_controller'),
        'config',
        'visualizer.rviz',
    ])

    rosbag_play = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', bag_path, '--rate', rate, '--clock'],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[{
            'use_sim_time': ParameterValue(True, value_type=bool),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'rate',
            default_value='1.0',
            description='Playback rate multiplier passed to ros2 bag play.',
        ),
        DeclareLaunchArgument(
            'bag_name',
            default_value='firstTrial1',
            description='Bag directory name under ulh_low_level_controller/rosbag.',
        ),
        rosbag_play,
        rviz_node,
    ])
