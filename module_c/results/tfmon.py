# Logs odom->base_link (wall time, x, y, yaw) from /tf for N seconds.
import sys, math, time, rclpy
from tf2_msgs.msg import TFMessage
rclpy.init(); n = rclpy.create_node('tfmon'); out = open(sys.argv[2], 'w')
def cb(m):
    for t in m.transforms:
        if t.child_frame_id == 'base_link':
            q = t.transform.rotation
            out.write(f'{time.time():.4f} {t.transform.translation.x:.4f} {t.transform.translation.y:.4f} {2*math.atan2(q.z, q.w):.4f}\n')
n.create_subscription(TFMessage, '/tf', cb, 100)
end = time.time() + float(sys.argv[1])
while time.time() < end: rclpy.spin_once(n, timeout_sec=0.05)
out.close()
