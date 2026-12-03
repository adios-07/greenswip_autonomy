# Module C: mock Nav2 server + RViz2. Then run nav2_commander_task.py in another terminal.
# Run: ros2 launch module_c.launch.py [rviz:=false]   (from this folder)
import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    # Show the same footprint the Nav2 costmap is configured with.
    with open(os.path.join(HERE, 'nav2_params_snippet.yaml')) as f:
        params = yaml.safe_load(f)
    footprint = params['local_costmap']['local_costmap']['ros__parameters']['footprint']
    turning_radius = params['planner_server']['ros__parameters']['GridBased']['minimum_turning_radius']
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(executable=os.path.join(HERE, 'mock_nav2_server.py'), output='screen',
             parameters=[{'footprint': footprint, 'min_turning_radius': turning_radius}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(HERE, 'module_c.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
