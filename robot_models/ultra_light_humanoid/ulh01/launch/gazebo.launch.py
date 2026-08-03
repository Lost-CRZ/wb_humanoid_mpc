from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model = LaunchConfiguration('model')
    entity = LaunchConfiguration('entity')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')

    urdf_path = PathJoinSubstitution([
        FindPackageShare('ulh01'),
        'urdf',
        model,
    ])

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            ])
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items(),
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_ulh01',
        output='screen',
        arguments=[
            '-name', entity,
            '-file', urdf_path,
            '-x', x,
            '-y', y,
            '-z', z,
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='ULH01.urdf'),
        DeclareLaunchArgument('entity', default_value='ULH01'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.2'),
        gazebo,
        spawn_robot,
    ])
