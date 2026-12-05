# Module C: GreenSwip's mock Nav2 server (with the executor fix) + RViz2.
# Then run nav2_commander_task.py in another terminal.
# Run: ros2 launch module_c.launch.py [rviz:=false]   (from this folder)
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        # The server reads planner, controller and footprint from our params file and logs them.
        Node(executable=os.path.join(HERE, 'mock_nav2_server.py'), output='screen',
             parameters=[{'params_file': os.path.join(HERE, 'nav2_params_snippet.yaml')}]),
        # The mock publishes everything in 'map' but no TF, so RViz would report that 'map' does not exist.
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(HERE, 'module_c.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
