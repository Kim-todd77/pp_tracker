import time
import math

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist
from visualization_msgs.msg import Marker


class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit')

        # 파라미터
        self.declare_parameter('lookahead', 0.4)       # L_d [m]
        self.declare_parameter('search_window', 40)    # 최근접 점 검색 범위 [점 개수]
        self.declare_parameter('speed', 0.15)          # 전진 속도 [m/s]
        self.declare_parameter('max_w', 2.0)           # 최대 각속도 [rad/s]
        self.declare_parameter('goal_tol', 0.05)       # 도착 판정 거리 [m]
        self.Ld = self.get_parameter('lookahead').value
        self.window = self.get_parameter('search_window').value
        self.v = self.get_parameter('speed').value
        self.max_w = self.get_parameter('max_w').value
        self.goal_tol = self.get_parameter('goal_tol').value

        # 상태
        self.x = None
        self.y = None
        self.yaw = None
        self.path = []
        self.nearest_idx = 0
        self.goal_reached = False

        # 구독 / 발행 / 타이머
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.path_sub = self.create_subscription(Path, '/path', self.path_callback, 10)
        self.marker_pub = self.create_publisher(Marker, '/lookahead_marker', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.05, self.control_loop)   # 20 Hz

    # ---------- 콜백: 저장만 ----------
    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x = p.x
        self.y = p.y
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)

    def path_callback(self, msg):
        new_path = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        if new_path != self.path:
            self.path = new_path
            self.nearest_idx = 0
            self.goal_reached = False
            self.get_logger().info(f'new path received: {len(self.path)} points')

    # ---------- 계산 ----------
    def find_nearest(self):
        start = self.nearest_idx
        end = min(start + self.window, len(self.path))
        best_idx = start
        best_dist = float('inf')
        for i in range(start, end):
            px, py = self.path[i]
            d = math.hypot(px - self.x, py - self.y)
            if d < best_dist:
                best_dist = d
                best_idx = i
        self.nearest_idx = best_idx
        return best_idx

    def find_target(self, start_idx):
        for i in range(start_idx, len(self.path)):
            px, py = self.path[i]
            if math.hypot(px - self.x, py - self.y) >= self.Ld:
                return i
        return len(self.path) - 1

    def publish_marker(self, tx, ty):
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'lookahead'
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.position.x = tx
        m.pose.position.y = ty
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 0.1
        m.color.r = 1.0
        m.color.a = 1.0
        self.marker_pub.publish(m)

    def stop(self):
        self.cmd_pub.publish(Twist())

    # ---------- 메인 루프 ----------
    def control_loop(self):
        if self.x is None or not self.path:
            self.stop()
            return

        nearest = self.find_nearest()
        target = self.find_target(nearest)
        tx, ty = self.path[target]
        self.publish_marker(tx, ty)

        # 도착 판정 (원은 시작점=끝점이라 '목표점이 마지막 점'인지도 같이 확인)
        gx, gy = self.path[-1]
        if target == len(self.path) - 1 and math.hypot(gx - self.x, gy - self.y) < self.goal_tol:
            if not self.goal_reached:
                self.get_logger().info('goal reached')
                self.goal_reached = True
            self.stop()
            return

        # 목표점 → 로봇 좌표계
        dx = tx - self.x
        dy = ty - self.y
        x_r = math.cos(self.yaw) * dx + math.sin(self.yaw) * dy
        y_r = -math.sin(self.yaw) * dx + math.cos(self.yaw) * dy

        # 곡률 → 각속도
        L = math.hypot(dx, dy)
        if L < 1e-6:
            self.stop()
            return
        kappa = 2.0 * y_r / (L * L)
        w = self.v * kappa
        w = max(-self.max_w, min(self.max_w, w))

        cmd = Twist()
        cmd.linear.x = self.v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args,
               signal_handler_options=SignalHandlerOptions.NO)
    node = PurePursuit()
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
