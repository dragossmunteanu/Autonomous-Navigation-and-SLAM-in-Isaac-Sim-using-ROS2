import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import cv2
import time

class MapAnalyzer(Node):
    def __init__(self):
        super().__init__('map_analyzer')

        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(PointStamped, '/clicked_point', self.clicked_point_callback, 10)
        self.publisher = self.create_publisher(PointStamped, '/clicked_point', 10)

        self.latest_map = None
        self.current_pose = None

    def odom_callback(self, msg):
        self.current_pose = msg.pose.pose

    def map_callback(self, msg):
        self.latest_map = msg

    def clicked_point_callback(self, msg):
        if self.latest_map is None or self.current_pose is None:
            self.get_logger().warn("Nu există hartă sau poziție curentă disponibilă.")
            return

        target_x = msg.point.x
        target_y = msg.point.y

        # Extrage date din hartă
        width = self.latest_map.info.width
        height = self.latest_map.info.height
        resolution = self.latest_map.info.resolution
        origin = self.latest_map.info.origin.position
        data = np.array(self.latest_map.data, dtype=np.int8).reshape((height, width))

        def world_to_map(x, y):
            mx = int((x - origin.x) / resolution)
            my = int((y - origin.y) / resolution)
            return mx, my

        def map_to_world(mx, my):
            x = mx * resolution + origin.x
            y = my * resolution + origin.y
            return x, y

        start_x = self.current_pose.position.x
        start_y = self.current_pose.position.y
        mx0, my0 = world_to_map(start_x, start_y)
        mx1, my1 = world_to_map(target_x, target_y)

        # Verifică dacă traiectoria e liberă
        line_pixels = cv2.line(np.zeros_like(data, dtype=np.uint8), (mx0, my0), (mx1, my1), 1, 1)
        obstacle_found = np.any((data == 100) & (line_pixels == 1))

        if not obstacle_found:
            self.get_logger().info("Traiectorie liberă. Punctul este valid.")
            self.publisher.publish(msg)
        else:
            self.get_logger().warn("Traiectorie cu obstacole. Se caută punct alternativ...")
            # Caută cel mai apropiat punct liber
            free_indices = np.argwhere(data == 0)
            min_dist = float('inf')
            closest = None
            for mx, my in free_indices:
                dist = np.hypot(mx - mx1, my - my1)
                if dist < min_dist:
                    min_dist = dist
                    closest = (mx, my)

            if closest:
                x_alt, y_alt = map_to_world(*closest)
                new_msg = PointStamped()
                new_msg.header = msg.header
                new_msg.point.x = x_alt
                new_msg.point.y = y_alt
                new_msg.point.z = 0.0

                self.get_logger().info(f"🔁 Punct alternativ publicat: ({x_alt:.2f}, {y_alt:.2f})")
                self.publisher.publish(new_msg)
            else:
                self.get_logger().error("❌ Nu s-a găsit un punct alternativ valid.")

def main(args=None):
    rclpy.init(args=args)
    node = MapAnalyzer()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
