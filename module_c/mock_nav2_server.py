#!/usr/bin/env python3
"""Lightweight stand-in for Nav2 (the provided mock_nav2_server.py was an empty file).

Serves the FollowWaypoints action that BasicNavigator.followWaypoints() calls, and drives a
simulated Ackermann vehicle through the waypoints so RViz2 can show it:
  TF        map -> odom (identity), odom -> base_link (vehicle pose)
  /mock_nav2/footprint  geometry_msgs/PolygonStamped  rectangle in base_link
  /mock_nav2/waypoints  visualization_msgs/MarkerArray  numbered goals (green = done, orange = active)
  /mock_nav2/trail      nav_msgs/Path  path driven so far
Motion: pure pursuit towards the active waypoint, curvature limited to 1 / min_turning_radius,
no reversing. Waypoint orientation is ignored; a waypoint counts as reached within goal_tolerance.
"""
import ast
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped, TransformStamped
from nav_msgs.msg import Path
from nav2_msgs.action import FollowWaypoints
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


class MockNav2Server(Node):
    def __init__(self):
        super().__init__('mock_nav2_server')
        self.declare_parameter('footprint', '[[0.4, 0.3], [0.4, -0.3], [-0.4, -0.3], [-0.4, 0.3]]')
        self.declare_parameter('speed', 0.4)
        self.declare_parameter('min_turning_radius', 1.2)
        self.declare_parameter('lookahead', 1.0)
        self.declare_parameter('goal_tolerance', 0.3)
        p = lambda n: self.get_parameter(n).value
        self.footprint = ast.literal_eval(p('footprint'))
        self.speed, self.max_curv = p('speed'), 1.0 / p('min_turning_radius')
        self.lookahead, self.tol = p('lookahead'), p('goal_tolerance')

        self.lock = threading.Lock()
        self.x = self.y = self.yaw = 0.0
        self.target = None          # (x, y) the vehicle drives to, None = stopped
        self.waypoints, self.done = [], 0

        cb = ReentrantCallbackGroup()  # lets the sim timer run while a goal is executing
        self.tf = TransformBroadcaster(self)
        StaticTransformBroadcaster(self).sendTransform(self.stamped('map', 'odom', 0.0, 0.0, 0.0))
        self.fp_pub = self.create_publisher(PolygonStamped, '/mock_nav2/footprint', 10)
        self.wp_pub = self.create_publisher(MarkerArray, '/mock_nav2/waypoints', 10)
        self.trail_pub = self.create_publisher(Path, '/mock_nav2/trail', 10)
        self.trail = Path()
        self.trail.header.frame_id = 'map'

        ActionServer(self, FollowWaypoints, 'follow_waypoints', execute_callback=self.execute,
                     goal_callback=self.on_goal,
                     cancel_callback=lambda _: CancelResponse.ACCEPT,  # rclpy rejects cancels by default
                     callback_group=cb)
        self.dt = 0.05
        self.create_timer(self.dt, self.step, callback_group=cb)
        self.get_logger().info('Mock Nav2 ready: action /follow_waypoints')

    def stamped(self, parent, child, x, y, yaw):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    def on_goal(self, goal):
        if any(ps.header.frame_id != 'map' for ps in goal.poses):
            self.get_logger().error('Rejecting goal: all waypoints must be in the map frame')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def step(self):
        with self.lock:
            if self.target is not None:
                dx, dy = self.target[0] - self.x, self.target[1] - self.y
                alpha = math.atan2(dy, dx) - self.yaw
                alpha = math.atan2(math.sin(alpha), math.cos(alpha))
                curv = 2.0 * math.sin(alpha) / max(self.lookahead, math.hypot(dx, dy))
                curv = max(-self.max_curv, min(self.max_curv, curv))  # Ackermann turning limit
                self.yaw += self.speed * curv * self.dt
                self.x += self.speed * math.cos(self.yaw) * self.dt
                self.y += self.speed * math.sin(self.yaw) * self.dt
            x, y, yaw = self.x, self.y, self.yaw
            wps, done, active = list(self.waypoints), self.done, self.target is not None

        now = self.get_clock().now().to_msg()
        self.tf.sendTransform(self.stamped('odom', 'base_link', x, y, yaw))
        fp = PolygonStamped()
        fp.header.stamp, fp.header.frame_id = now, 'base_link'
        fp.polygon.points = [Point32(x=float(px), y=float(py)) for px, py in self.footprint]
        self.fp_pub.publish(fp)

        if active:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = x, y
            self.trail.poses.append(ps)
        self.trail.header.stamp = now
        self.trail_pub.publish(self.trail)

        markers = MarkerArray()
        for i, (wx, wy) in enumerate(wps):
            for kind in (Marker.SPHERE, Marker.TEXT_VIEW_FACING):
                m = Marker()
                m.header.frame_id, m.header.stamp = 'map', now
                m.ns, m.id, m.type = ('wp' if kind == Marker.SPHERE else 'label'), i, kind
                m.pose.position.x, m.pose.position.y = wx, wy
                m.pose.position.z = 0.0 if kind == Marker.SPHERE else 0.5
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.35
                m.color.a = 1.0
                if kind == Marker.TEXT_VIEW_FACING:
                    m.text = f'WP{i + 1}'
                    m.color.r = m.color.g = m.color.b = 1.0
                elif i < done:
                    m.color.g = 0.8
                else:
                    m.color.r, m.color.g = 1.0, (0.5 if i == done else 0.2)
                markers.markers.append(m)
        self.wp_pub.publish(markers)

    def execute(self, goal_handle):
        poses = goal_handle.request.poses
        self.get_logger().info(f'FollowWaypoints: {len(poses)} waypoints')
        with self.lock:
            self.waypoints = [(ps.pose.position.x, ps.pose.position.y) for ps in poses]
            self.done = 0
        feedback = FollowWaypoints.Feedback()
        result = FollowWaypoints.Result()

        for i, (wx, wy) in enumerate(self.waypoints):
            with self.lock:
                self.target = (wx, wy)
            feedback.current_waypoint = i
            goal_handle.publish_feedback(feedback)
            self.get_logger().info(f'Driving to waypoint {i + 1} ({wx:.1f}, {wy:.1f})')
            while True:
                if goal_handle.is_cancel_requested:
                    with self.lock:
                        self.target = None  # stop the vehicle where it is
                    goal_handle.canceled()
                    self.get_logger().warn(f'Goal canceled on the way to waypoint {i + 1}: vehicle stopped')
                    return result
                with self.lock:
                    if math.hypot(wx - self.x, wy - self.y) < self.tol:
                        self.done = i + 1
                        break
                time.sleep(self.dt)
            self.get_logger().info(f'Reached waypoint {i + 1}')

        with self.lock:
            self.target = None
        goal_handle.succeed()
        self.get_logger().info('All waypoints reached')
        return result


def main():
    rclpy.init()
    node = MockNav2Server()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
