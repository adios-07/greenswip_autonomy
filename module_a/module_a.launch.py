# Module A: mock sensors + base_footprint->imu_link static TF + EKF, started together.
# Run: ros2 launch module_a.launch.py [rviz:=false]   (from this folder)
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'mock_sensors.py')], output='screen'),
        # Mock IMU is stamped imu_link but nothing published this frame. Zero offset is an
        # assumption: the mock gives no mounting position (document in README).
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'base_footprint', '--child-frame-id', 'imu_link']),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[os.path.join(HERE, 'ekf_fixed.yaml')], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(HERE, 'module_a.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
