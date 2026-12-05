import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_dir = get_package_share_directory('ultra_map_sim')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'ultra_robot.urdf.xacro')
    world_path = os.path.join(pkg_dir, 'worlds', 'plus.world')

    # 1. Gazebo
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

    # NOTE: The calibration script requires raw terminal access.
    # After this launch file starts, run in a SEPARATE terminal:
    #   cd /media/v/Data/ros2_ws
    #   python3 src/ultra_map_sim/src/ultra_calibration.py

    return LaunchDescription([gazebo, robot_state, spawn])
