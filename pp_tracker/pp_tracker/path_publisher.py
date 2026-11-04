import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

from pp_tracker.path_utils import make_line, make_circle, make_figure8


class PathPublisher(Node):
    def __init__(self):
        super().__init__('path_publisher')

        # 실행할 때 경로 종류를 고를 수 있게 파라미터로 받는다 (기본값: circle)
        self.declare_parameter('path_type', 'circle')
        path_type = self.get_parameter('path_type').value

        if path_type == 'line':
            points = make_line()
        elif path_type == 'figure8':
            points = make_figure8()
        else:
            points = make_circle()

        # 점 리스트 → Path 메시지 (한 번만 만들어 둔다)
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'
        for x, y in points:
            pose = PoseStamped()
            pose.header.frame_id = 'odom'
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            self.path_msg.poses.append(pose)

        # 발행자 + 1초마다 재발행하는 타이머
        self.pub = self.create_publisher(Path, '/path', 10)
        self.timer = self.create_timer(1.0, self.timer_callback)

        self.get_logger().info(f'path_type={path_type}, {len(points)} points')

    def timer_callback(self):
        self.path_msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.path_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PathPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
