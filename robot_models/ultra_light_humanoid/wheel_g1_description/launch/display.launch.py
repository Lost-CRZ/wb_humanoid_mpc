from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _launch_setup(context):
    package_share = Path(get_package_share_directory('wheel_g1_description'))
    xacro_path = package_share / 'urdf' / 'wheel_g1.urdf.xacro'
    rviz_config = package_share / 'rviz' / 'wheel_g1.rviz'

    mappings = {
        'left_mount_xyz': LaunchConfiguration('left_mount_xyz').perform(context),
        'left_mount_rpy': LaunchConfiguration('left_mount_rpy').perform(context),
        'right_mount_xyz': LaunchConfiguration('right_mount_xyz').perform(context),
        'right_mount_rpy': LaunchConfiguration('right_mount_rpy').perform(context),
    }
    robot_description = xacro.process_file(
        str(xacro_path), mappings=mappings
    ).toxml()

    use_gui = LaunchConfiguration('use_gui')
    use_sim_time = LaunchConfiguration('use_sim_time')
    common_parameters = [
        {'robot_description': robot_description},
        {'use_sim_time': use_sim_time},
    ]

    return [
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            parameters=common_parameters,
            condition=IfCondition(use_gui),
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=common_parameters,
            condition=UnlessCondition(use_gui),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='wheel_g1_robot_state_publisher',
            output='screen',
            parameters=common_parameters,
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', str(rviz_config)],
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'left_mount_xyz',
            default_value='0.039 0 0.0406',
            description='Left ULH01 mount translation in left_ankle_roll_link',
        ),
        DeclareLaunchArgument(
            'left_mount_rpy',
            default_value='0 0 0',
            description='Left ULH01 mount rotation in left_ankle_roll_link',
        ),
        DeclareLaunchArgument(
            'right_mount_xyz',
            default_value='0.039 0 0.0406',
            description='Right ULH01 mount translation in right_ankle_roll_link',
        ),
        DeclareLaunchArgument(
            'right_mount_rpy',
            default_value='0 0 0',
            description='Right ULH01 mount rotation in right_ankle_roll_link',
        ),
        DeclareLaunchArgument(
            'use_gui',
            default_value='true',
            description='Use joint_state_publisher_gui when true',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the simulation clock when true',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
