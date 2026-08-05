from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    model_path = LaunchConfiguration('model_path')
    joint_torque_topic = LaunchConfiguration('joint_torque_topic')
    joint_states_topic = LaunchConfiguration('joint_states_topic')
    simulation_rate_hz = LaunchConfiguration('simulation_rate_hz')
    publish_rate_hz = LaunchConfiguration('publish_rate_hz')
    command_timeout_s = LaunchConfiguration('command_timeout_s')
    max_substeps_per_update = LaunchConfiguration('max_substeps_per_update')
    wait_for_first_torque_command = LaunchConfiguration('wait_for_first_torque_command')
    enable_viewer = LaunchConfiguration('enable_viewer')
    viewer_rate_hz = LaunchConfiguration('viewer_rate_hz')
    publish_clock = LaunchConfiguration('publish_clock')
    spawn_wheels_on_ground = LaunchConfiguration('spawn_wheels_on_ground')
    wheel_ground_clearance = LaunchConfiguration('wheel_ground_clearance')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    g1_description_path = LaunchConfiguration('g1_description_path')
    ulh01_description_path = LaunchConfiguration('ulh01_description_path')
    wheel_description_path = LaunchConfiguration('wheel_description_path')
    rviz_config_path = LaunchConfiguration('rviz_config_path')
    world_frame_id = LaunchConfiguration('world_frame_id')
    robot_root_frame_id = LaunchConfiguration('robot_root_frame_id')
    use_ankle_dynamics_qp_ros = LaunchConfiguration('use_ankle_dynamics_qp_ros')
    g1_pinocchio_urdf_path = LaunchConfiguration('g1_pinocchio_urdf_path')
    ulh01_pinocchio_urdf_path = LaunchConfiguration('ulh01_pinocchio_urdf_path')
    ankle_dynamics_qp_config_path = LaunchConfiguration('ankle_dynamics_qp_config_path')
    left_ulh01_joint_states_topic = LaunchConfiguration('left_ulh01_joint_states_topic')
    right_ulh01_joint_states_topic = LaunchConfiguration('right_ulh01_joint_states_topic')
    g1_base_odom_topic = LaunchConfiguration('g1_base_odom_topic')
    left_ulh01_base_odom_topic = LaunchConfiguration('left_ulh01_base_odom_topic')
    right_ulh01_base_odom_topic = LaunchConfiguration('right_ulh01_base_odom_topic')
    centroidal_publish_rate_hz = LaunchConfiguration('centroidal_publish_rate_hz')
    controller_startup_hold_s = LaunchConfiguration('controller_startup_hold_s')

    default_model_path = PathJoinSubstitution([
        FindPackageShare('wheel_g1_description'),
        'mujoco',
        'wheel_g1.xml',
    ])
    default_g1_description_path = PathJoinSubstitution([
        FindPackageShare('g1_description'),
        'g1_29dof.urdf',
    ])
    default_ulh01_description_path = PathJoinSubstitution([
        FindPackageShare('ulh01'),
        'urdf',
        'ULH01.urdf',
    ])
    default_wheel_description_path = PathJoinSubstitution([
        FindPackageShare('wheel_g1_description'),
        'urdf',
        'wheel_g1.urdf.xacro',
    ])
    default_rviz_config_path = PathJoinSubstitution([
        FindPackageShare('ulh_low_level_controller'),
        'config',
        'visualizer.rviz',
    ])
    default_g1_pinocchio_urdf_path = PathJoinSubstitution([
        FindPackageShare('g1_description'),
        'g1_29dof.urdf',
    ])
    default_ulh01_pinocchio_urdf_path = PathJoinSubstitution([
        FindPackageShare('ulh01'),
        'urdf',
        'ULH01.urdf',
    ])
    default_ankle_dynamics_qp_config_path = PathJoinSubstitution([
        FindPackageShare('ulh_low_level_controller'),
        'config',
        'controller.yaml',
    ])

    g1_robot_description = ParameterValue(
        Command(['xacro ', g1_description_path]),
        value_type=str,
    )
    ulh01_robot_description = ParameterValue(
        Command(['xacro ', ulh01_description_path]),
        value_type=str,
    )
    wheel_robot_description = ParameterValue(
        Command(['xacro ', wheel_description_path]),
        value_type=str,
    )

    mujoco_node = Node(
        package='ulh_low_level_controller',
        executable='mujoco_simulation_node',
        name='mujoco_simulation_node',
        output='screen',
        parameters=[{
            'model_path': model_path,
            'joint_torque_topic': joint_torque_topic,
            'joint_states_topic': joint_states_topic,
            'left_ulh01_joint_states_topic': left_ulh01_joint_states_topic,
            'right_ulh01_joint_states_topic': right_ulh01_joint_states_topic,
            'simulation_rate_hz': ParameterValue(simulation_rate_hz, value_type=float),
            'publish_rate_hz': ParameterValue(publish_rate_hz, value_type=float),
            'command_timeout_s': ParameterValue(command_timeout_s, value_type=float),
            'max_substeps_per_update': ParameterValue(max_substeps_per_update, value_type=int),
            'wait_for_first_torque_command': ParameterValue(
                wait_for_first_torque_command,
                value_type=bool,
            ),
            'enable_viewer': ParameterValue(enable_viewer, value_type=bool),
            'viewer_rate_hz': ParameterValue(viewer_rate_hz, value_type=float),
            'publish_clock': ParameterValue(publish_clock, value_type=bool),
            'spawn_wheels_on_ground': ParameterValue(spawn_wheels_on_ground, value_type=bool),
            'wheel_ground_clearance': ParameterValue(wheel_ground_clearance, value_type=float),
            'world_frame_id': world_frame_id,
            'base_frame_id': robot_root_frame_id,
            'left_ulh01_odom_topic': left_ulh01_base_odom_topic,
            'right_ulh01_odom_topic': right_ulh01_base_odom_topic,
            'use_sim_time': False,
        }],
    )

    low_level_controller_node = Node(
        package='ulh_low_level_controller',
        executable='low_level_controller_node',
        name='low_level_controller_node',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'capture_initial_pose_as_default': True,
            'startup_hold_s': ParameterValue(controller_startup_hold_s, value_type=float),
        }],
    )

    robot_description_parameter_node = Node(
        package='ulh_low_level_controller',
        executable='robot_description_parameter_node',
        name='robot_description_parameters',
        output='screen',
        parameters=[{
            'g1_robot_description': g1_robot_description,
            'ulh01_robot_description': ulh01_robot_description,
            'wheel_robot_description': wheel_robot_description,
        }],
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': wheel_robot_description,
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
        remappings=[
            ('joint_states', joint_states_topic),
        ],
    )

    ankle_dynamic_qp_node = Node(
        package='ulh_low_level_controller',
        executable='ankle_dynamic_qp_node',
        name='ankle_dynamic_qp_node',
        output='screen',
        condition=IfCondition(use_ankle_dynamics_qp_ros),
        arguments=[
            '--g1-urdf-path', g1_pinocchio_urdf_path,
            '--ulh01-urdf-path', ulh01_pinocchio_urdf_path,
            '--controller-config-path', ankle_dynamics_qp_config_path,
        ],
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'g1_joint_states_topic': joint_states_topic,
            'left_ulh01_joint_states_topic': left_ulh01_joint_states_topic,
            'right_ulh01_joint_states_topic': right_ulh01_joint_states_topic,
            'g1_base_odom_topic': g1_base_odom_topic,
            'left_ulh01_base_odom_topic': left_ulh01_base_odom_topic,
            'right_ulh01_base_odom_topic': right_ulh01_base_odom_topic,
            'g1_centroidal_states_topic': 'G1CentroidalStates',
            'left_ulh01_centroidal_states_topic': 'LeftULH01CentroidalStates',
            'right_ulh01_centroidal_states_topic': 'RightULH01CentroidalStates',
            'g1_centroidal_marker_topic': 'G1CentroidalMarkers',
            'left_ulh01_centroidal_marker_topic': 'LeftULH01CentroidalMarkers',
            'right_ulh01_centroidal_marker_topic': 'RightULH01CentroidalMarkers',
            'ankle_roll_torque_topic': joint_torque_topic,
            'ankle_dynamics_qp_solution_topic': 'AnkleDynamicsQPSolution',
            'centroidal_frame_id': world_frame_id,
            'centroidal_publish_rate_hz': ParameterValue(
                centroidal_publish_rate_hz,
                value_type=float,
            ),
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', rviz_config_path],
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'model_path',
            default_value=default_model_path,
            description='Path to the MuJoCo XML model.',
        ),
        DeclareLaunchArgument(
            'g1_description_path',
            default_value=default_g1_description_path,
            description='Path to the base G1 URDF/xacro description.',
        ),
        DeclareLaunchArgument(
            'ulh01_description_path',
            default_value=default_ulh01_description_path,
            description='Path to the ULH01 URDF/xacro description.',
        ),
        DeclareLaunchArgument(
            'wheel_description_path',
            default_value=default_wheel_description_path,
            description='Path to the full wheeled G1 URDF/xacro description.',
        ),
        DeclareLaunchArgument(
            'rviz_config_path',
            default_value=default_rviz_config_path,
            description='Path to the RViz config file.',
        ),
        DeclareLaunchArgument(
            'world_frame_id',
            default_value='world',
            description='World frame used by MuJoCo, TF, odometry, and RViz.',
        ),
        DeclareLaunchArgument(
            'robot_root_frame_id',
            default_value='pelvis',
            description='Robot root frame published dynamically from the MuJoCo free-base pose.',
        ),
        DeclareLaunchArgument(
            'use_ankle_dynamics_qp_ros',
            default_value='true',
            description='Launch the AnkleDynamicsQPROS centroidal publisher node.',
        ),
        DeclareLaunchArgument(
            'g1_pinocchio_urdf_path',
            default_value=default_g1_pinocchio_urdf_path,
            description='URDF path used by Pinocchio for the G1 centroidal model.',
        ),
        DeclareLaunchArgument(
            'ulh01_pinocchio_urdf_path',
            default_value=default_ulh01_pinocchio_urdf_path,
            description='URDF path used by Pinocchio for the ULH01 centroidal model.',
        ),
        DeclareLaunchArgument(
            'ankle_dynamics_qp_config_path',
            default_value=default_ankle_dynamics_qp_config_path,
            description='YAML config path containing the ankle_dynamics_qp section.',
        ),
        DeclareLaunchArgument(
            'left_ulh01_joint_states_topic',
            default_value='left_ulh01_joint_states',
            description='JointState topic for the standalone left ULH01 centroidal model.',
        ),
        DeclareLaunchArgument(
            'right_ulh01_joint_states_topic',
            default_value='right_ulh01_joint_states',
            description='JointState topic for the standalone right ULH01 centroidal model.',
        ),
        DeclareLaunchArgument(
            'g1_base_odom_topic',
            default_value='odom',
            description='Odometry topic carrying the G1 floating-base world-aligned pose.',
        ),
        DeclareLaunchArgument(
            'left_ulh01_base_odom_topic',
            default_value='left_ulh01_odom',
            description='Odometry topic carrying the left ULH01 floating-base world-aligned pose.',
        ),
        DeclareLaunchArgument(
            'right_ulh01_base_odom_topic',
            default_value='right_ulh01_odom',
            description='Odometry topic carrying the right ULH01 floating-base world-aligned pose.',
        ),
        DeclareLaunchArgument(
            'centroidal_publish_rate_hz',
            default_value='100.0',
            description='Centroidal numeric and RViz marker publish rate.',
        ),
        DeclareLaunchArgument(
            'controller_startup_hold_s',
            default_value='0.25',
            description='Sim-time hold before the low-level controller publishes torque commands.',
        ),
        DeclareLaunchArgument(
            'joint_torque_topic',
            default_value='joint_cmd_torque',
            description='sensor_msgs/msg/JointState topic carrying torque commands in effort.',
        ),
        DeclareLaunchArgument(
            'joint_states_topic',
            default_value='joint_states',
            description='sensor_msgs/msg/JointState topic published by the MuJoCo simulation.',
        ),
        DeclareLaunchArgument(
            'simulation_rate_hz',
            default_value='1000.0',
            description='MuJoCo simulation step rate.',
        ),
        DeclareLaunchArgument(
            'publish_rate_hz',
            default_value='500.0',
            description='Joint state publish rate.',
        ),
        DeclareLaunchArgument(
            'command_timeout_s',
            default_value='0.25',
            description='Seconds before stale torque commands are zeroed.',
        ),
        DeclareLaunchArgument(
            'max_substeps_per_update',
            default_value='5',
            description='Maximum MuJoCo catch-up steps per wall-time update.',
        ),
        DeclareLaunchArgument(
            'wait_for_first_torque_command',
            default_value='true',
            description='Publish default state but do not step MuJoCo until the first torque command arrives.',
        ),
        DeclareLaunchArgument(
            'enable_viewer',
            default_value='true',
            description='Open a native MuJoCo visualization window when viewer support is built.',
        ),
        DeclareLaunchArgument(
            'viewer_rate_hz',
            default_value='60.0',
            description='MuJoCo viewer render rate.',
        ),
        DeclareLaunchArgument(
            'publish_clock',
            default_value='false',
            description='Publish /clock. Disabled by default because runtime uses wall/system time.',
        ),
        DeclareLaunchArgument(
            'spawn_wheels_on_ground',
            default_value='true',
            description='Move the floating base so all wheels spawn just above ground contact.',
        ),
        DeclareLaunchArgument(
            'wheel_ground_clearance',
            default_value='0.001',
            description='Ground-spawn clearance above first wheel contact height.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use ROS simulation time. Disabled by default so ROS stamps use wall/system time.',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz for manual visualization setup.',
        ),
        low_level_controller_node,
        mujoco_node,
        robot_description_parameter_node,
        robot_state_publisher_node,
        ankle_dynamic_qp_node,
        rviz_node,
    ])
