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
    # world_path = os.path.join(pkg_dir, 'worlds', 'plus.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'plus_obstacle.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'square.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'u_shape.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'maze.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 's_shape.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'v_shape.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'h_shape.world')
    world_path = os.path.join(pkg_dir, 'worlds', 'h_shape_3x.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 't_shape.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'o_shape.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'x_shape.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'triangle.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'curved_o_shape.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 'c_shape_curved.world')
    # world_path = os.path.join(pkg_dir, 'worlds', 's_shape_curved.world')

    # Declare the gui launch argument
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Set to "false" to run headless.'
    )

    # 1. Start Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch'), '/gazebo.launch.py']),
        launch_arguments={'world': world_path, 'gui': LaunchConfiguration('gui')}.items()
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
            # -- plus.world / plus_obstacle.world --
            # '-x', '-0.7', '-y', '1.5', '-z', '0.1', '-Y', '0.0',
            # -- square.world --
            # '-x', '-1.7', '-y', '1.7', '-z', '0.1', '-Y', '0.0',
            # -- u_shape.world --
            # '-x', '-1.5', '-y', '1.8', '-z', '0.1', '-Y', '0.0',
            # -- maze.world --
            # '-x', '-2.2', '-y', '2.2', '-z', '0.1', '-Y', '0.0',
            # -- s_shape.world --
            # '-x', '-1.7', '-y', '1.7', '-z', '0.1', '-Y', '0.0',
            # -- v_shape.world --
            # '-x', '-1.7', '-y', '1.7', '-z', '0.1', '-Y', '0.0',
            # -- h_shape.world --
            # '-x', '-1.7', '-y', '1.7', '-z', '0.1', '-Y', '-1.57',
            # -- h_shape_3x.world --
            '-x', '-5.5', '-y', '5.5', '-z', '0.1', '-Y', '-1.57',
            # -- t_shape.world --
            # '-x', '-1.7', '-y', '1.7', '-z', '0.1', '-Y', '0.0',
            # -- o_shape.world --
            # '-x', '-1.7', '-y', '1.7', '-z', '0.1', '-Y', '0.0',
            # -- x_shape.world --
            # '-x', '0.0', '-y', '1.7', '-z', '0.1', '-Y', '0.0',
            # -- triangle.world --
            # '-x', '-1.5', '-y', '-1.5', '-z', '0.1', '-Y', '0.0',
            # -- curved_o_shape.world --
            # '-x', '0.0', '-y', '2.5', '-z', '0.1', '-Y', '0.0',
            # -- c_shape_curved.world --
            # '-x', '0.0', '-y', '3.0', '-z', '0.1', '-Y', '0.0',
            # -- s_shape_curved.world --
            # '-x', '0.0', '-y', '3.0', '-z', '0.1', '-Y', '0.0',
        ],
        output='screen'
    )

    # 4. Navigator Node
    navigator = Node(
        package='ultra_map_sim',
        executable='ultra_nav_node',
        output='screen',
        parameters=[os.path.join(pkg_dir, 'config', 'nav_params.yaml'),
                    {'use_sim_time': True}]
    )

    return LaunchDescription([
        gui_arg,
        gazebo,
        robot_state,
        spawn,
        navigator
    ])
