# Logs wall time of footprint + pose msgs; publishes /pause_nav True at t=sys.argv[1] (s after start; <0 = never).
import sys, time, rclpy
from geometry_msgs.msg import PolygonStamped, PoseStamped
from std_msgs.msg import Bool
rclpy.init(); n = rclpy.create_node('watch'); out = open(sys.argv[3], 'w'); t0 = time.time()
n.create_subscription(PolygonStamped, '/local_costmap/published_footprint', lambda m: out.write(f'{time.time()-t0:.3f} fp {m.polygon.points[0].x:.3f} {m.polygon.points[0].y:.3f}\n' if m.polygon.points else f'{time.time()-t0:.3f} fp empty\n'), 10)
n.create_subscription(PoseStamped, '/simulated_nav_pose', lambda m: out.write(f'{time.time()-t0:.3f} pose {m.pose.position.x:.3f} {m.pose.position.y:.3f}\n'), 10)
pub = n.create_publisher(Bool, '/pause_nav', 10); at = float(sys.argv[1]); sent = False
while time.time() - t0 < float(sys.argv[2]):
    rclpy.spin_once(n, timeout_sec=0.01)
    if at >= 0 and not sent and time.time() - t0 >= at:
        pub.publish(Bool(data=True)); sent = True; out.write(f'{time.time()-t0:.3f} SENT pause\n')
out.close()
