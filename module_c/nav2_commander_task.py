#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# (x, y, yaw) in the map frame. Each is outside the 1.2 m turning circle of the previous heading.
WAYPOINTS = [(3.0, 0.0, 0.0), (5.0, 2.5, math.pi / 2), (3.0, 5.0, math.pi)]


def make_pose(nav, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x, pose.pose.position.y = x, y
    pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


def main():
    rclpy.init()
    nav = BasicNavigator()
    # No waitUntilNav2Active(): it waits for amcl / bt_navigator lifecycle nodes, which the mock
    # server does not run, so it would block forever. followWaypoints() waits for the action server itself.

    pause = {'requested': False}

    def on_pause(msg):
        # Only set a flag: cancelTask() spins the node, and spinning again inside a callback is not allowed.
        if msg.data:
            pause['requested'] = True

    # The subscription lives on the navigator node, so isTaskComplete()'s spin also delivers /pause_nav.
    nav.create_subscription(Bool, '/pause_nav', on_pause, 10)

    poses = [make_pose(nav, *wp) for wp in WAYPOINTS]
    if not nav.followWaypoints(poses):
        nav.get_logger().error('Waypoint mission rejected')
        rclpy.shutdown()
        return

    last_wp = -1
    while not nav.isTaskComplete():  # spins up to 0.1 s per call
        if pause['requested']:
            nav.get_logger().warn('/pause_nav True received: aborting the active navigation task')
            nav.cancelTask()
            break
        fb = nav.getFeedback()
        if fb and fb.current_waypoint != last_wp:
            last_wp = fb.current_waypoint
            x, y, _ = WAYPOINTS[last_wp]
            nav.get_logger().info(f'Heading to waypoint {last_wp + 1}/{len(WAYPOINTS)} ({x:.1f}, {y:.1f})')

    while not nav.isTaskComplete():  # collect the final status after a cancel
        pass

    result = nav.getResult()
    if result == TaskResult.SUCCEEDED:
        nav.get_logger().info('Mission complete: all 3 waypoints reached')
    elif result == TaskResult.CANCELED:
        nav.get_logger().warn('Mission canceled by /pause_nav')
    else:
        nav.get_logger().error(f'Mission ended with result {result}')

    nav.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
