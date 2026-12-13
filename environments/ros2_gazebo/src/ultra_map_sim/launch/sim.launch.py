import os
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SPAWNS = {
    'plus':           ('0.45', '1.65', '0.1', '3.14159'),
    'plus_obstacle':  ('-0.75', '1.95', '0.1', '0.0'),
    'square':         ('-1.65', '1.65', '0.1', '0.0'),
    'u_shape':        ('-1.73', '1.65', '0.1', '0.0'),
    'maze':           ('-1.95', '1.95', '0.1', '0.0'),
    's_shape':        ('-1.65', '1.65', '0.1', '-1.57'),
    's_shape_3x':     ('-5.25', '5.25', '0.1', '-1.57'),
    'v_shape':        ('-1.65', '1.65', '0.1', '0.0'),
    'h_shape':        ('1.50', '1.50', '0.1', '-1.57'),
    'h_shape_3x':     ('-5.40', '5.40', '0.1', '-1.57'),
    't_shape':        ('-1.65', '1.65', '0.1', '0.0'),
    'o_shape':        ('-2.55', '2.55', '0.1', '0.0'),
    'x_shape':        ('0.0', '1.80', '0.1', '0.0'),
    'triangle':       ('-2.3', '-2.6', '0.1', '0.0'),
    'curved_o_shape': ('-0.5', '3.1', '0.1', '0.0'),
    'c_shape_curved': ('0.0', '3.0', '0.1', '0.0'),
    's_shape_curved': ('0.0', '3.0', '0.1', '0.0'),
    'calibration':    ('-0.5', '1.5', '0.1', '0.0'),
    'empty':          ('0.0', '0.0', '0.1', '0.0'),
}


# Corner-wall references for worlds whose spawn sits at (wall_x + sx*margin, wall_y + sy*margin),
# where margin = min_safe_dist + corner_align_front_mount_m from params_file (default 0.45 m).
DYNAMIC_CORNER_SPAWNS = {
    'square':        (-2.1, +1.0,  2.1, -1.0, '0.1', '0.0'),
    'plus':          ( 0.90,-1.0,  2.10,-1.0, '0.1', '3.14159'),
    'plus_obstacle': (-1.20,+1.0,  2.40,-1.0, '0.1', '0.0'),
    'h_shape':       ( 1.95,-1.0,  1.95,-1.0, '0.1', '-1.57'),
    'h_shape_3x':    (-5.85,+1.0,  5.85,-1.0, '0.1', '-1.57'),
    'maze':          (-2.4, +1.0,  2.4, -1.0, '0.1', '0.0'),
    's_shape':       (-2.1, +1.0,  2.1, -1.0, '0.1', '-1.57'),
    's_shape_3x':    (-5.7, +1.0,  5.7, -1.0, '0.1', '-1.57'),
    'v_shape':       (-2.1, +1.0,  2.1, -1.0, '0.1', '0.0'),
    't_shape':       (-2.1, +1.0,  2.1, -1.0, '0.1', '0.0'),
    'o_shape':       (-3.0, +1.0,  3.0, -1.0, '0.1', '0.0'),
    'x_shape':       ( 0.0,  0.0,  2.25,-1.0, '0.1', '0.0'),
}


def _read_margin(params_file):
    min_safe = 0.30
    front_mount = 0.15
    try:
        with open(params_file, 'r') as f:
            text = f.read()
        m1 = re.search(r'^\s*min_safe_dist\s*:\s*([0-9.]+)', text, re.MULTILINE)
        m2 = re.search(r'^\s*corner_align_front_mount_m\s*:\s*([0-9.]+)', text, re.MULTILINE)
        if m1:
            min_safe = float(m1.group(1))
        if m2:
            front_mount = float(m2.group(1))
    except OSError:
        pass
    return min_safe + front_mount


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('ultra_map_sim')
    world_name = LaunchConfiguration('world').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context) or os.path.join(
        pkg_dir, 'config', 'params.yaml'
    )

    if world_name in DYNAMIC_CORNER_SPAWNS:
        wx, sx, wy, sy, default_z, default_Y = DYNAMIC_CORNER_SPAWNS[world_name]
        margin = _read_margin(params_file)
        default_x = f'{wx + sx * margin:.3f}'
        default_y = f'{wy + sy * margin:.3f}'
    else:
        default_x, default_y, default_z, default_Y = SPAWNS.get(
            world_name, ('0.0', '0.0', '0.1', '0.0')
        )

    x = LaunchConfiguration('x').perform(context) or default_x
    y = LaunchConfiguration('y').perform(context) or default_y
    z = LaunchConfiguration('z').perform(context) or default_z
    Y = LaunchConfiguration('Y').perform(context) or default_Y

    world_path = os.path.join(pkg_dir, 'worlds', f'{world_name}.world')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'ultra_robot.urdf.xacro')

    autostart = LaunchConfiguration('autostart').perform(context).lower() in ('true', '1', 'yes')
    startup_mode = LaunchConfiguration('startup_mode').perform(context)
    if not startup_mode:
        startup_mode = 'map' if autostart else 'idle'

    web_enable = LaunchConfiguration('web_enable').perform(context).lower() in ('true', '1', 'yes')
    port = int(LaunchConfiguration('port').perform(context))
    mapping_mode = LaunchConfiguration('mapping_mode').perform(context)
    map_file = LaunchConfiguration('map_file').perform(context)
    nav_start_x = int(LaunchConfiguration('nav_start_x').perform(context))
    nav_start_y = int(LaunchConfiguration('nav_start_y').perform(context))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_path, 'gui': LaunchConfiguration('gui')}.items(),
    )

    robot_state = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', urdf_path]), value_type=str),
            'use_sim_time': True,
        }],
    )

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'ultra_robot',
            '-topic', 'robot_description',
            '-x', x, '-y', y, '-z', z, '-Y', Y,
        ],
        output='screen',
    )

    overrides = {
        'use_sim_time': True,
        'autostart': autostart,
        'startup_mode': startup_mode,
        'mapping_mode': mapping_mode,
        'web_enable': web_enable,
        'web_port': port,
        'nav_start_x': nav_start_x,
        'nav_start_y': nav_start_y,
    }
    if map_file:
        overrides['map_file'] = map_file

    bridge = Node(
        package='ultra_map_sim',
        executable='ultra_ros_bridge_node',
        output='screen',
        parameters=[params_file, overrides],
    )

    return [gazebo, robot_state, spawn, bridge]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='curved_o_shape'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('startup_mode', default_value=''),
        DeclareLaunchArgument('mapping_mode', default_value='offline'),
        DeclareLaunchArgument('web_enable', default_value='true'),
        DeclareLaunchArgument('port', default_value='8081'),
        DeclareLaunchArgument('map_file', default_value=''),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('nav_start_x', default_value='-1'),
        DeclareLaunchArgument('nav_start_y', default_value='-1'),
        DeclareLaunchArgument('x', default_value=''),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('z', default_value=''),
        DeclareLaunchArgument('Y', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
