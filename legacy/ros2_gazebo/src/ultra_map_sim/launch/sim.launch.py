import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('ultra_map_sim')
    
    # Selected world name
    world_name = LaunchConfiguration('world').perform(context)
    
    # Default spawn poses for each world
    # Mapping: world_name -> (x, y, z, Yaw)
    spawns = {
        'plus':           ('0.7', '1.5', '0.1', '3.14159'),
        'plus_obstacle':  ('-0.5', '1.5', '0.1', '0.0'),
        'square':         ('-1.7', '1.7', '0.1', '0.0'),
        'u_shape':        ('-1.5', '1.8', '0.1', '0.0'),
        'maze':           ('-2.2', '2.2', '0.1', '0.0'),
        's_shape':        ('-1.7', '1.7', '0.1', '-1.57'),
        'v_shape':        ('-1.7', '1.7', '0.1', '0.0'),
        'h_shape':        ('1.7', '1.7', '0.1', '-1.57'),
        'h_shape_3x':     ('-5.5', '5.5', '0.1', '-1.57'),
        't_shape':        ('-1.7', '1.7', '0.1', '0.0'),
        'o_shape':        ('-1.7', '1.7', '0.1', '0.0'),
        'x_shape':        ('0.0', '1.7', '0.1', '0.0'),
        'triangle':       ('-2.3', '-2.6', '0.1', '0.0'),
        'curved_o_shape': ('-0.5', '3.1', '0.1', '0.0'),
        'c_shape_curved': ('0.0', '3.0', '0.1', '0.0'),
        's_shape_curved': ('0.0', '3.0', '0.1', '0.0'),
    }

    # Get coords from dictionary or use fallbacks for custom worlds
    default_x, default_y, default_z, default_Y = spawns.get(world_name, ('0.0', '0.0', '0.1', '0.0'))
    
    # Prefer explicit arguments if provided, otherwise use world defaults
    x = LaunchConfiguration('x').perform(context) if context.launch_configurations.get('x') else default_x
    y = LaunchConfiguration('y').perform(context) if context.launch_configurations.get('y') else default_y
    z = LaunchConfiguration('z').perform(context) if context.launch_configurations.get('z') else default_z
    Y = LaunchConfiguration('Y').perform(context) if context.launch_configurations.get('Y') else default_Y

    world_path = os.path.join(pkg_dir, 'worlds', f'{world_name}.world')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'ultra_robot.urdf.xacro')

    # 1. Start Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch'), '/gazebo.launch.py']),
        launch_arguments={'world': world_path}.items()
    )

    # 2. Robot State Publisher
    robot_state = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', urdf_path]), value_type=str), 'use_sim_time': True}]
    )

    # 3. Spawn Robot
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'ultra_robot',
            '-topic', 'robot_description',
            '-x', x, '-y', y, '-z', z, '-Y', Y,
        ],
        output='screen'
    )

    # 4. Mapper Node
    mapper = Node(
        package='ultra_map_sim',
        executable='ultra_mapper_node',
        output='screen',
        parameters=[os.path.join(pkg_dir, 'config', 'params.yaml'),
                    {'use_sim_time': True}]
    )

    return [gazebo, robot_state, spawn, mapper]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='curved_o_shape', description='World name (without .world)'),
        DeclareLaunchArgument('x', default_value='', description='Robot spawn X override'),
        DeclareLaunchArgument('y', default_value='', description='Robot spawn Y override'),
        DeclareLaunchArgument('z', default_value='', description='Robot spawn Z override'),
        DeclareLaunchArgument('Y', default_value='', description='Robot spawn Yaw override'),
        OpaqueFunction(function=launch_setup)
    ])



