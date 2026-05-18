import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import cv2
from cv_bridge import CvBridge
from std_msgs.msg import Header
import math

class Analyzerbeta(Node):
    def __init__(self):
        super().__init__('analyzer_beta')
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.clicked_pub = self.create_publisher(PointStamped, '/clicked_point', 10)
        self.bridge = CvBridge()
        self.latest_map = None
        self.robot_pose = None
        self.initial_command_sent = False
        self.timer = self.create_timer(0.2, self.process_map)
        self.target_reached = False
        self.get_logger().info("🧠 Analyzerbeta activ. Trimite punctul cel mai apropiat fără obstacol din contur.")

    def odom_callback(self, msg):
        self.robot_pose = msg.pose.pose

    def map_callback(self, msg):
        self.latest_map = msg

    def send_point(self, x, y):
        msg = PointStamped()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.point.x = x
        msg.point.y = y
        msg.point.z = 0.0
        self.clicked_pub.publish(msg)
        self.get_logger().info(f"📌 Punct trimis: ({x:.2f}, {y:.2f})")

    def bresenham_check(self, x0, y0, x1, y1, data, origin_x, origin_y, resolution, width, height):
        px0 = int((x0 - origin_x) / resolution)
        py0 = int((y0 - origin_y) / resolution)
        px1 = int((x1 - origin_x) / resolution)
        py1 = int((y1 - origin_y) / resolution)

        dx = abs(px1 - px0)
        dy = abs(py1 - py0)
        sx = 1 if px0 < px1 else -1
        sy = 1 if py0 < py1 else -1
        err = dx - dy

        while px0 != px1 or py0 != py1:
            if 0 <= py0 < height and 0 <= px0 < width:
                if data[py0][px0] == 100:
                    return False  # obstacle found
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                px0 += sx
            if e2 < dx:
                err += dx
                py0 += sy
        return True

    def process_map(self):
        if self.latest_map is None or self.robot_pose is None or self.target_reached:
            return

        width = self.latest_map.info.width
        height = self.latest_map.info.height
        resolution = self.latest_map.info.resolution
        origin_x = self.latest_map.info.origin.position.x
        origin_y = self.latest_map.info.origin.position.y

        data = np.array(self.latest_map.data, dtype=np.int8).reshape((height, width))
        img = np.zeros_like(data, dtype=np.uint8)
        img[data == 0] = 254
        img[data == 100] = 0
        img[data == -1] = 205

        _, binary = cv2.threshold(img, 180, 255, cv2.THRESH_BINARY)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
        eroded = cv2.erode(binary, kernel, iterations=1)

        contours, _ = cv2.findContours(eroded, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            self.get_logger().warn("❌ Niciun contur detectat.")
            return

        largest = max(contours, key=cv2.contourArea)
        rx = self.robot_pose.position.x
        ry = self.robot_pose.position.y

        best_point = None
        min_dist = float('inf')

        for point in largest:
            px, py = point[0][0], point[0][1]
            wx = origin_x + px * resolution
            wy = origin_y + py * resolution
            dist = math.hypot(wx - rx, wy - ry)

            if self.bresenham_check(rx, ry, wx, wy, data, origin_x, origin_y, resolution, width, height):
                if dist < min_dist:
                    min_dist = dist
                    best_point = (wx, wy)

        if best_point:
            self.send_point(best_point[0], best_point[1])
            self.target_reached = True


def main(args=None):
    rclpy.init(args=args)
    node = Analyzerbeta()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
