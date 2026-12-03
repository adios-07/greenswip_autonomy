# Samples /odometry/filtered: rate, yaw vs mock ground truth (theta=atan2(x/2, 1-y/2)), jumps.
import math, sys, rclpy
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node('probe')
rows = []
def cb(m):
    p = m.pose.pose; q = p.orientation
    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    truth = math.atan2(p.position.x/2, 1 - p.position.y/2)
    rows.append((n.get_clock().now().nanoseconds*1e-9, p.position.x, p.position.y, yaw, truth))
n.create_subscription(Odometry, '/odometry/filtered', cb, 50)
end = n.get_clock().now().nanoseconds*1e-9 + float(sys.argv[1])
while n.get_clock().now().nanoseconds*1e-9 < end: rclpy.spin_once(n, timeout_sec=0.1)
d = lambda a: (a + math.pi) % (2*math.pi) - math.pi
print(f'msgs={len(rows)} rate={len(rows)/float(sys.argv[1]):.2f}Hz')
for r in rows[::len(rows)//8 or 1]: print(f'  x={r[1]:+.2f} y={r[2]:+.2f} yaw={math.degrees(r[3]):+7.1f} truth={math.degrees(r[4]):+7.1f} err={math.degrees(d(r[3]-r[4])):+7.1f}')
steps = [math.hypot(b[1]-a[1], b[2]-a[2]) for a, b in zip(rows, rows[1:])]
ysteps = [abs(math.degrees(d(b[3]-a[3]))) for a, b in zip(rows, rows[1:])]
print(f'max pos step={max(steps):.3f} m (expect ~0.013), max yaw step={max(ysteps):.2f} deg (expect ~0.4)')
