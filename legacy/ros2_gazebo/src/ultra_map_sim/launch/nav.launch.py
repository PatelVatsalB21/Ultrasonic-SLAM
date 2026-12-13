import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    IncludeLaunchDescription,
    DeclareLaunchArgument,
    OpaqueFunction,
    ExecuteProcess,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

# Default spawn poses for each world
# Mapping: world_name -> (x, y, z, Yaw)
SPAWNS = {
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
    'calibration':    ('-0.5', '1.5', '0.1', '0.0'),
    'empty':          ('0.0', '0.0', '0.1', '0.0'),
}

def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('ultra_map_sim')
    
    world_name = LaunchConfiguration('world').perform(context)
    default_x, default_y, default_z, default_Y = SPAWNS.get(world_name, ('0.0', '0.0', '0.1', '0.0'))
    
    # Prefer explicit arguments if provided, otherwise use world defaults
    x = LaunchConfiguration('x').perform(context) if context.launch_configurations.get('x') else default_x
    y = LaunchConfiguration('y').perform(context) if context.launch_configurations.get('y') else default_y
    z = LaunchConfiguration('z').perform(context) if context.launch_configurations.get('z') else default_z
    Y = LaunchConfiguration('Y').perform(context) if context.launch_configurations.get('Y') else default_Y

    world_path = os.path.join(pkg_dir, 'worlds', f'{world_name}.world')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'ultra_robot.urdf.xacro')

    params_file = LaunchConfiguration('params_file').perform(context)
    if not params_file:
        params_file = os.path.join(pkg_dir, 'config', 'nav_params.yaml')

    gui_val = LaunchConfiguration('gui')

    # 1. Start Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch'), '/gazebo.launch.py']),
        launch_arguments={'world': world_path, 'gui': gui_val}.items()
    )

    # 2. Robot State Publisher
    robot_state = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', urdf_path]), value_type=str), 'use_sim_time': True}]
    )

    # 3. Spawn Robot (same position as mapper start)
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

    # 4. Navigator Node
    map_file_override = LaunchConfiguration('map_file').perform(context)
    node_params = [params_file, {'use_sim_time': True}]
    if map_file_override:
        node_params.append({'map_file': map_file_override})

    navigator = Node(
        package='ultra_map_sim',
        executable='ultra_nav_node',
        output='screen',
        parameters=node_params
    )

    actions = [gazebo, robot_state, spawn, navigator]

    # Optional 5: Launch Web Dashboard
    dashboard_str = LaunchConfiguration('dashboard').perform(context).lower()
    if dashboard_str in ('true', '1', 'yes'):
        port = LaunchConfiguration('port').perform(context)
        server_script = os.path.join(pkg_dir, 'web', 'nav_server.py')
        dashboard_cmd = ExecuteProcess(
            cmd=['python3', server_script, '--port', port],
            output='screen'
        )
        actions.append(dashboard_cmd)

    return actions

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='h_shape_3x', description='World name (without .world)'),
        DeclareLaunchArgument('gui', default_value='true', description='Set to "false" to run Gazebo headless (saves CPU/RAM)'),
        DeclareLaunchArgument('dashboard', default_value='false', description='Set to "true" to launch nav_server.py dashboard'),
        DeclareLaunchArgument('port', default_value='8081', description='Port for nav_server.py web dashboard (default 8081)'),
        DeclareLaunchArgument('map_file', default_value='', description='Optional override for map output file path'),
        DeclareLaunchArgument('params_file', default_value='', description='Override path to nav_params.yaml'),
        DeclareLaunchArgument('x', default_value='', description='Robot spawn X override'),
        DeclareLaunchArgument('y', default_value='', description='Robot spawn Y override'),
        DeclareLaunchArgument('z', default_value='', description='Robot spawn Z override'),
        DeclareLaunchArgument('Y', default_value='', description='Robot spawn Yaw override'),
        OpaqueFunction(function=launch_setup)
    ])
