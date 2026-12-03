# Records /cmd_vel (t, vx, wz) and sends /manual_override True at t=on, False at t=off.
import sys, rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
on, off, dur, out = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
rclpy.init(); n = rclpy.create_node('recorder'); t0 = None; rows = []; sent = set()
now = lambda: n.get_clock().now().nanoseconds * 1e-9
def cb(m):
    global t0
    if t0 is None: t0 = now()
    rows.append((now() - t0, m.linear.x, m.angular.z, 'ovr' if 'on' in sent and 'off' not in sent else ''))
n.create_subscription(Twist, '/cmd_vel', cb, 50)
pub = n.create_publisher(Bool, '/manual_override', 10)
end = now() + dur
while now() < end:
    rclpy.spin_once(n, timeout_sec=0.005)
    if t0 is None: continue
    t = now() - t0
    if t >= on and 'on' not in sent: pub.publish(Bool(data=True)); sent.add('on'); rows.append((t, None, None, 'SENT True'))
    if t >= off and 'off' not in sent: pub.publish(Bool(data=False)); sent.add('off'); rows.append((t, None, None, 'SENT False'))
with open(out, 'w') as f:
    for r in rows: f.write(f'{r[0]:.4f} {r[1]} {r[2]} {r[3]}\n')
