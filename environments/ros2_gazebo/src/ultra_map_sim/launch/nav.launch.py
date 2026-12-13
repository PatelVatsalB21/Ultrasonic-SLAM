import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_dir = get_package_share_directory('ultra_map_sim')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='h_shape_3x'),
        DeclareLaunchArgument('gui', default_value='true'),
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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'sim.launch.py')),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'gui': LaunchConfiguration('gui'),
                'startup_mode': 'nav',
                'web_enable': LaunchConfiguration('web_enable'),
                'port': LaunchConfiguration('port'),
                'map_file': LaunchConfiguration('map_file'),
                'params_file': LaunchConfiguration('params_file'),
                'nav_start_x': LaunchConfiguration('nav_start_x'),
                'nav_start_y': LaunchConfiguration('nav_start_y'),
                'x': LaunchConfiguration('x'),
                'y': LaunchConfiguration('y'),
                'z': LaunchConfiguration('z'),
                'Y': LaunchConfiguration('Y'),
            }.items(),
        ),
    ])
