from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model_path = LaunchConfiguration('model_path')
    pd_config_path = LaunchConfiguration('pd_config_path')
    monitor_config_path = LaunchConfiguration('monitor_config_path')
    qp_config_path = LaunchConfiguration('qp_config_path')
    model_info_path = LaunchConfiguration('model_info_path')
    robot_description_path = LaunchConfiguration('robot_description_path')
    rviz_config_path = LaunchConfiguration('rviz_config_path')
    simulation_rate_hz = LaunchConfiguration('simulation_rate_hz')
    control_rate_hz = LaunchConfiguration('control_rate_hz')
    visualizer_rate_hz = LaunchConfiguration('visualizer_rate_hz')
    joint_states_topic = LaunchConfiguration('joint_states_topic')
    world_frame_id = LaunchConfiguration('world_frame_id')
    base_frame_id = LaunchConfiguration('base_frame_id')
    left_local_frame = LaunchConfiguration('left_local_frame')
    right_local_frame = LaunchConfiguration('right_local_frame')
    left_local_cmd_topic = LaunchConfiguration('left_local_cmd_topic')
    right_local_cmd_topic = LaunchConfiguration('right_local_cmd_topic')
    use_rviz = LaunchConfiguration('use_rviz')

    default_model_path = PathJoinSubstitution([
        FindPackageShare('wheel_g1_description'),
        'mujoco',
        'wheel_g1.xml',
    ])
    default_pd_config_path = PathJoinSubstitution([
        FindPackageShare('ulh_low_level_controller'),
        'config',
        'pd_param.yaml',
    ])
    default_qp_config_path = PathJoinSubstitution([
        FindPackageShare('ulh_low_level_controller'),
        'config',
        'controller.yaml',
    ])
    default_monitor_config_path = PathJoinSubstitution([
        FindPackageShare('ulh_low_level_controller'),
        'config',
        'monitor.yaml',
    ])
    default_model_info_path = PathJoinSubstitution([
        FindPackageShare('ulh_low_level_controller'),
        'config',
        'wheel_g1_model_info.yaml',
    ])
    default_robot_description_path = PathJoinSubstitution([
        FindPackageShare('wheel_g1_description'),
        'urdf',
        'wheel_g1.urdf.xacro',
    ])
    default_rviz_config_path = PathJoinSubstitution([
        FindPackageShare('ulh_low_level_controller'),
        'config',
        'visualizer.rviz',
    ])

    robot_description = ParameterValue(
        Command(['xacro ', robot_description_path]),
        value_type=str,
    )

    sim_core_loop = Node(
        package='ulh_low_level_controller',
        executable='sim_core_loop_node',
        name='sim_core_loop_node',
        output='screen',
        parameters=[{
            'model_path': model_path,
            'pd_config_path': pd_config_path,
            'monitor_config_path': monitor_config_path,
            'qp_config_path': qp_config_path,
            'model_info_path': model_info_path,
            'robot_description': robot_description,
            'simulation_rate_hz': ParameterValue(simulation_rate_hz, value_type=float),
            'control_rate_hz': ParameterValue(control_rate_hz, value_type=float),
            'visualizer_rate_hz': ParameterValue(visualizer_rate_hz, value_type=float),
            'joint_states_topic': joint_states_topic,
            'world_frame_id': world_frame_id,
            'base_frame_id': base_frame_id,
            'left_local_frame': left_local_frame,
            'right_local_frame': right_local_frame,
            'left_local_cmd_topic': left_local_cmd_topic,
            'right_local_cmd_topic': right_local_cmd_topic,
            'use_sim_time': True,
        }],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        remappings=[
            ('joint_states', joint_states_topic),
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', rviz_config_path],
        parameters=[{
            'use_sim_time': True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value=default_model_path),
        DeclareLaunchArgument('pd_config_path', default_value=default_pd_config_path),
        DeclareLaunchArgument('monitor_config_path', default_value=default_monitor_config_path),
        DeclareLaunchArgument('qp_config_path', default_value=default_qp_config_path),
        DeclareLaunchArgument('model_info_path', default_value=default_model_info_path),
        DeclareLaunchArgument(
            'robot_description_path',
            default_value=default_robot_description_path,
        ),
        DeclareLaunchArgument('rviz_config_path', default_value=default_rviz_config_path),
        DeclareLaunchArgument('simulation_rate_hz', default_value='2000.0'),
        DeclareLaunchArgument('control_rate_hz', default_value='500.0'),
        DeclareLaunchArgument('visualizer_rate_hz', default_value='60.0'),
        DeclareLaunchArgument('joint_states_topic', default_value='joint_states'),
        DeclareLaunchArgument('world_frame_id', default_value='world'),
        DeclareLaunchArgument('base_frame_id', default_value='pelvis'),
        DeclareLaunchArgument('left_local_frame', default_value='left_ulh_attach_link'),
        DeclareLaunchArgument('right_local_frame', default_value='right_ulh_attach_link'),
        DeclareLaunchArgument('left_local_cmd_topic', default_value='left_2wd2ws/cmd_vel'),
        DeclareLaunchArgument('right_local_cmd_topic', default_value='right_2wd2ws/cmd_vel'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        sim_core_loop,
        robot_state_publisher,
        rviz,
    ])
