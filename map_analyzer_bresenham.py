import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import cv2
from PIL import Image
from std_msgs.msg import Header

class MapAnalyzer(Node):
    def __init__(self):
        super().__init__('map_analyzer')

        self.declare_parameter('tolerance', 5.0)

        self.map = None
        self.map_metadata = None
        self.goal_point = None
        self.robot_pose = None
        self.initial_command_sent = False

        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.point_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.pub = self.create_publisher(PointStamped, '/clicked_point', 10)

        self.get_logger().info("🗺️ MapAnalyzer activat")

    def map_callback(self, msg):
        self.map = np.array(msg.data, dtype=np.int8).reshape((msg.info.height, msg.info.width))
        self.map_metadata = msg.info

        if not self.initial_command_sent and self.robot_pose is not None:
            self.send_initial_point()
            self.initial_command_sent = True

    def odom_callback(self, msg):
        self.robot_pose = msg.pose.pose

    def point_callback(self, msg):
        if self.map is None or self.map_metadata is None or self.robot_pose is None:
            self.get_logger().warn("⚠️ Lipsesc datele necesare: hartă, metadate sau poziție robot")
            return

        self.goal_point = msg.point

        origin_x = self.map_metadata.origin.position.x
        origin_y = self.map_metadata.origin.position.y
        res = self.map_metadata.resolution
        height = self.map_metadata.height

        # Convert occupancy values to grayscale
        data = np.zeros_like(self.map, dtype=np.uint8)
        data[self.map == 0] = 254
        data[self.map == 100] = 0
        data[self.map == -1] = 205

        # Extrage contururile
        _, binary = cv2.threshold(data, 210, 255, cv2.THRESH_BINARY)
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        eroded = cv2.erode(binary, kernel, iterations=1)
        contours, _ = cv2.findContours(eroded, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            self.get_logger().warn("⚠️ Niciun contur detectat în hartă")
            return

        mask = np.zeros_like(eroded)
        cv2.drawContours(mask, contours, -1, 255, -1)

        dist = cv2.distanceTransform(mask, distanceType=cv2.DIST_L2, maskSize=5)
        _, max_val, _, max_loc = cv2.minMaxLoc(dist)

        # Poziția robotului
        current_px = int((self.robot_pose.position.x - origin_x) / res)
        current_py = int(height - ((self.robot_pose.position.y - origin_y) / res))

        # Poziția punctului țintă
        goal_px = int((msg.point.x - origin_x) / res)
        goal_py = int(height - ((msg.point.y - origin_y) / res))

        # Verifică linia dintre robot și țintă
        line = self.bresenham(current_px, current_py, goal_px, goal_py)
        blocked = False
        for x, y in line:
            if 0 <= y < self.map.shape[0] and 0 <= x < self.map.shape[1]:
                if self.map[y, x] == 100:
                    blocked = True
                    break

        if blocked:
            self.get_logger().warn("🚫 Traiectorie blocată de obstacole — se caută punct alternativ")
            alt = self.find_nearest_free(goal_px, goal_py)
            if alt:
                alt_msg = PointStamped()
                alt_msg.header = msg.header
                alt_msg.point.x = origin_x + alt[0] * res
                alt_msg.point.y = origin_y + ((height - alt[1]) * res)
                alt_msg.point.z = 0.0
                self.pub.publish(alt_msg)
                self.get_logger().info(f"✅ Publicat punct alternativ: ({alt_msg.point.x:.2f}, {alt_msg.point.y:.2f})")
            else:
                self.get_logger().error("❌ Nu s-a găsit punct alternativ liber")
        else:
            self.pub.publish(msg)
            self.get_logger().info("✅ Traiectoria este liberă — publicat punctul original")

    def send_initial_point(self):
        origin_x = self.map_metadata.origin.position.x
        origin_y = self.map_metadata.origin.position.y
        res = self.map_metadata.resolution
        height = self.map_metadata.height

        # Calculează punctul la +0.5 pe axa x față de poziția inițială
        initial_x = self.robot_pose.position.x + 0.5
        initial_y = self.robot_pose.position.y

        msg = PointStamped()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.point.x = initial_x
        msg.point.y = initial_y
        msg.point.z = 0.0

        self.pub.publish(msg)
        self.get_logger().info(f"🚀 Punct inițial trimis: ({initial_x:.2f}, {initial_y:.2f})")

    def bresenham(self, x0, y0, x1, y1):
        points = []
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy

        while True:
            points.append((x0, y0))
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy
        return points

    def find_nearest_free(self, gx, gy):
        for r in range(1, 15):
            for dx in range(-r, r+1):
                for dy in range(-r, r+1):
                    nx, ny = gx + dx, gy + dy
                    if 0 <= ny < self.map.shape[0] and 0 <= nx < self.map.shape[1]:
                        if self.map[ny, nx] == 0:
                            return (nx, ny)
        return None

def main(args=None):
    rclpy.init(args=args)
    node = MapAnalyzer()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
