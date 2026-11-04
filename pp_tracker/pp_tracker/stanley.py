import math
import time
 
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
 
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
 
 
def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))
 
 
def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)
 
 
class Stanley(Node):
    def __init__(self):
        super().__init__('stanley')
 
        # ---- parameters ----
        self.declare_parameter('v', 0.3)              # 목표 선속도 [m/s]
        self.declare_parameter('k', 1.0)              # cross-track gain
        self.declare_parameter('k_soft', 0.1)         # 저속 안정화 항 [m/s]
        self.declare_parameter('wheelbase', 0.3)      # 기준점~전륜(전방 기준점) 거리 [m]
        self.declare_parameter('max_steer', math.radians(30.0))
        self.declare_parameter('max_w', 1.5)          # 각속도 제한 [rad/s]
        self.declare_parameter('goal_tol', 0.15)      # 도착 판정 거리 [m]
        self.declare_parameter('search_window', 30)   # 최근접점 탐색 범위(인덱스)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('path_topic', '/path')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('rate', 20.0)
 
        gp = lambda n: self.get_parameter(n).value
        self.v = gp('v')
        self.k = gp('k')
        self.k_soft = gp('k_soft')
        self.L = gp('wheelbase')
        self.max_steer = gp('max_steer')
        self.max_w = gp('max_w')
        self.goal_tol = gp('goal_tol')
        self.window = int(gp('search_window'))
 
        # ---- state ----
        self.path = []        # [(x, y), ...]
        self.idx = 0          # 마지막 최근접 세그먼트 인덱스
        self.pose = None      # (x, y, yaw)
        self.done = False
 
        # ---- ROS I/O ----
        self.cmd_pub = self.create_publisher(Twist, gp('cmd_topic'), 10)
        self.create_subscription(Odometry, gp('odom_topic'), self.odom_callback, 10)
        self.create_subscription(Path, gp('path_topic'), self.path_callback, 10)
        self.create_timer(1.0 / gp('rate'), self.control_loop)
 
    # ------------------------------------------------------------
    def odom_callback(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))
 
    def path_callback(self, msg):
        self.path = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.idx = 0
        self.done = False
        self.get_logger().info(f'Path received: {len(self.path)} points')
 
    # ------------------------------------------------------------
    def nearest_segment(self, fx, fy):
        """전방 기준점에서 경로 세그먼트로의 최근접 투영점 탐색 (앞쪽 window 내에서만)."""
        best = (float('inf'), self.idx, 0.0)
        end = min(len(self.path) - 1, self.idx + self.window)
        for i in range(self.idx, end):
            x0, y0 = self.path[i]
            x1, y1 = self.path[i + 1]
            dx, dy = x1 - x0, y1 - y0
            seg2 = dx * dx + dy * dy
            if seg2 < 1e-9:
                continue
            t = max(0.0, min(1.0, ((fx - x0) * dx + (fy - y0) * dy) / seg2))
            px, py = x0 + t * dx, y0 + t * dy
            d2 = (fx - px) ** 2 + (fy - py) ** 2
            if d2 < best[0]:
                best = (d2, i, t)
        return best[1], best[2]
 
    def control_loop(self):
        if self.pose is None or len(self.path) < 2 or self.done:
            return
 
        x, y, yaw = self.pose
 
 
        # 1) 전방 기준점 (Stanley는 전륜축 기준)
        fx = x + self.L * math.cos(yaw)
        fy = y + self.L * math.sin(yaw)
 
        # 2) 최근접 세그먼트 및 경로 접선 방향
        i, t = self.nearest_segment(fx, fy)
        self.idx = i

        # 도착 판정
        gx, gy = self.path[-1]
        on_last_seg = (i >= len(self.path)-2)
        if on_last_seg and math.hypot(gx - x, gy - y) < self.goal_tol:
            self.get_logger().info('Goal reached')
            self.done = True
            self.stop()
            return

        x0, y0 = self.path[i]
        x1, y1 = self.path[i + 1]
        path_yaw = math.atan2(y1 - y0, x1 - x0)
        px, py = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
 
        # 3) 횡방향 오차: 경로 기준 왼쪽이 +
        e = (fx - px) * (-math.sin(path_yaw)) + (fy - py) * math.cos(path_yaw)
 
        # 4) Stanley 조향각
        heading_err = normalize_angle(path_yaw - yaw)
        cross_term = math.atan2(-self.k * e, self.k_soft + abs(self.v))
        delta = heading_err + cross_term
        delta = max(-self.max_steer, min(self.max_steer, delta))
 
        # 5) 조향각 -> 각속도 (bicycle model)
        w = self.v * math.tan(delta) / self.L
        w = max(-self.max_w, min(self.max_w, w))
 
        cmd = Twist()
        cmd.linear.x = self.v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)
 
    def stop(self):
        self.cmd_pub.publish(Twist())
 
 
def main(args=None):
    rclpy.init(args=args,
               signal_handler_options=SignalHandlerOptions.NO)
    node = Stanley()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            node.stop()
            time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
