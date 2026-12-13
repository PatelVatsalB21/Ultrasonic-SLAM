import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    IncludeLaunchDescription,
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('ultra_map_sim')
    
    world_name = LaunchConfiguration('world').perform(context)
    gui_val = LaunchConfiguration('gui').perform(context)
    rviz_config = os.path.join(pkg_dir, 'rviz', 'ultra_map.rviz')

    # Include sim.launch.py
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'world': world_name,
            'gui': gui_val,
            'autostart': LaunchConfiguration('autostart'),
            'dashboard': LaunchConfiguration('dashboard'),
            'port': LaunchConfiguration('port'),
        }.items()
    )

    # RViz2 Node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}]
    )

    return [sim_launch, rviz_node]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='curved_o_shape', description='World name (without .world)'),
        DeclareLaunchArgument('gui', default_value='false', description='Set to "true" to open Gazebo GUI alongside RViz'),
        DeclareLaunchArgument('autostart', default_value='false', description='Set to "true" to auto-publish /start_mapping'),
        DeclareLaunchArgument('dashboard', default_value='false', description='Set to "true" to launch web dashboard'),
        DeclareLaunchArgument('port', default_value='8081', description='Port for web dashboard'),
        OpaqueFunction(function=launch_setup)
    ])
