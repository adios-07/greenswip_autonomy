#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


def steer(err, deadband, max_ang):
    """Map normalised horizontal error [-1, 1] to angular.z.

    Zero inside the deadband; outside it, ramps from 0 (not from a step) to max_ang at the image edge,
    so crossing the deadband edge never kicks the steering. Target right of centre (err > 0) -> turn right (-z).
    """
    mag = abs(err)
    if mag <= deadband:
        return 0.0
    scaled = min((mag - deadband) / (1.0 - deadband), 1.0)
    return -np.sign(err) * scaled * max_ang


def forward_speed(ang, max_ang, max_lin, min_ratio):
    """Slow down linearly with turn sharpness: full speed straight, min_ratio * max_lin at max turn."""
    sharpness = min(abs(ang) / max_ang, 1.0)
    return max_lin * (1.0 - (1.0 - min_ratio) * sharpness)


class VisionControlNode(Node):
    def __init__(self):
        super().__init__('vision_control_node')
        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('center_deadband', 0.10)    # fraction of half image width (32 px at 640)
        self.declare_parameter('turn_speed_min_ratio', 0.3)  # forward speed at max turn, fraction of max
        self.declare_parameter('steer_smoothing', 0.3)     # EMA weight of new angular command, 0..1
        self.declare_parameter('watchdog_timeout', 0.40)   # s without a frame before stopping
        self.declare_parameter('watchdog_period', 0.05)    # s; worst-case stop = timeout + period = 0.45 s, under the 0.5 s limit

        p = lambda n: self.get_parameter(n).value
        self.max_lin, self.max_ang = p('max_linear_vel'), p('max_angular_vel')
        self.deadband, self.min_ratio = p('center_deadband'), p('turn_speed_min_ratio')
        self.alpha, self.timeout = p('steer_smoothing'), p('watchdog_timeout')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Bool, '/manual_override', self.on_override, 10)

        video_path = p('video_path')
        self.cap = cv2.VideoCapture(video_path)
        if not self.cap.isOpened():
            self.get_logger().error(f'Cannot open video: {video_path}')  # watchdog keeps /cmd_vel at zero

        self.override = False
        self.stopped_by_watchdog = False
        self.ang_filt = 0.0
        self.last_frame = self.get_clock().now()
        self.timer = self.create_timer(1.0 / 30.0, self.process_frame)
        self.watchdog = self.create_timer(p('watchdog_period'), self.check_watchdog)

    def publish_stop(self):
        self.ang_filt = 0.0  # no stale steering carried into the next autonomous command
        self.cmd_pub.publish(Twist())  # explicit all-zero Twist

    def on_override(self, msg):
        if msg.data != self.override:
            self.get_logger().warn('Manual override ON: halting' if msg.data else 'Manual override OFF: resuming')
        self.override = msg.data
        if msg.data:
            self.publish_stop()  # halt now, not at the next frame

    def check_watchdog(self):
        age = (self.get_clock().now() - self.last_frame).nanoseconds * 1e-9
        if age > self.timeout:
            if not self.stopped_by_watchdog:
                self.get_logger().warn(f'No camera frame for {age:.2f} s: watchdog stop')
                self.stopped_by_watchdog = True
            self.publish_stop()  # keep repeating zero while frames are missing

    def process_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            return  # stream ended or stalled: the watchdog brings the vehicle to a stop
        self.last_frame = self.get_clock().now()
        if self.stopped_by_watchdog:
            self.get_logger().info('Camera frames back')
            self.stopped_by_watchdog = False

        if self.override:
            self.publish_stop()
            return

        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([35, 60, 60]), np.array([85, 255, 255]))

        moments = cv2.moments(mask)
        cmd = Twist()

        if moments['m00'] > 500:
            cx = int(moments['m10'] / moments['m00'])
            err = (cx - (w // 2)) / (w / 2.0)
            target = steer(err, self.deadband, self.max_ang)
            # Low-pass the steering to damp frame-to-frame jitter; snap to 0 inside the deadband
            # so the vehicle drives straight at once instead of decaying slowly.
            self.ang_filt = 0.0 if target == 0.0 else self.alpha * target + (1 - self.alpha) * self.ang_filt
            ang = float(np.clip(self.ang_filt, -self.max_ang, self.max_ang))
            cmd.angular.z = ang
            cmd.linear.x = float(np.clip(forward_speed(ang, self.max_ang, self.max_lin, self.min_ratio),
                                         0.0, self.max_lin))
        else:
            self.ang_filt = 0.0  # target lost: stop rather than drive blind

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = VisionControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()  # leave the vehicle stopped on Ctrl-C
        node.cap.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
