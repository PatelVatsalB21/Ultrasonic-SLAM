# Similar to sim, but add RViz
from launch_ros.actions import Node as RosNode
# ... (copy from sim)

rviz_config = os.path.join(pkg_dir, 'rviz', 'ultra_map.rviz')
rviz = RosNode(
    package='rviz2',
    executable='rviz2',
    name='rviz2',
    output='screen',
    arguments=['-d', rviz_config]
)

# Add rviz to return list
