import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('ultra_map_sim')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'ultra_map.rviz')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
            'autostart': LaunchConfiguration('autostart'),
            'mapping_mode': LaunchConfiguration('mapping_mode'),
            'web_enable': LaunchConfiguration('web_enable'),
            'port': LaunchConfiguration('port'),
        }.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
    )

    return [sim_launch, rviz_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='curved_o_shape'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('mapping_mode', default_value='offline'),
        DeclareLaunchArgument('web_enable', default_value='true'),
        DeclareLaunchArgument('port', default_value='8081'),
        OpaqueFunction(function=launch_setup),
    ])
