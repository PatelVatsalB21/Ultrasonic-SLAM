import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_dir = get_package_share_directory('ultra_map_sim')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'ultra_robot.urdf.xacro')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='calibration',
        description='Calibration world (calibration or plus)'
    )
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Set to "false" to run headless'
    )

    # 1. Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch'), '/gazebo.launch.py']),
        launch_arguments={
            'world': [os.path.join(pkg_dir, 'worlds', ''), LaunchConfiguration('world'), '.world'],
            'gui': LaunchConfiguration('gui')
        }.items()
    )

    # 2. Robot State Publisher
    robot_state = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(Command(['xacro ', urdf_path]), value_type=str),
                     'use_sim_time': True}]
    )

    # 3. Spawn Robot
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'ultra_robot',
            '-topic', 'robot_description',
            '-x', '-0.5', '-y', '1.5', '-z', '0.1', '-Y', '0.0'
        ],
        output='screen'
    )

    return LaunchDescription([world_arg, gui_arg, gazebo, robot_state, spawn])
