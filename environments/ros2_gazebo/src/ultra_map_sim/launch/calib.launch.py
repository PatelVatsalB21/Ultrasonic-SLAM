import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_dir = get_package_share_directory('ultra_map_sim')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='calibration'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('port', default_value='8081'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'sim.launch.py')),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'gui': LaunchConfiguration('gui'),
                'autostart': 'false',
                'web_enable': 'true',
                'port': LaunchConfiguration('port'),
            }.items(),
        ),
    ])
