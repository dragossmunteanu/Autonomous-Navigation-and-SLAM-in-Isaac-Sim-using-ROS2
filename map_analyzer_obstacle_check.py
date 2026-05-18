import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import numpy as np
import cv2
from bresenham import bresenham

class MapAnalyzer(Node):
    def __init__(self):
        super().__init__('map_analyzer')

        self.bridge = CvBridge()
        self.subscription_map = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.subscription_goal = self.create_subscription(PointStamped, '/clicked_point', self.clicked_point_callback, 10)
        self.latest_map = None
        self.map_info = None
        self.current_goal = None

    def map_callback(self, msg):
        self.latest_map = msg.data
        self.map_info = msg.info

    def clicked_point_callback(self, msg):
        self.current_goal = msg.point
        if self.latest_map is not None and self.map_info is not None:
            # Poziția actuală va fi (0, 0) pentru test – în realitate o preiei din odom sau TF
            start = PointStamped()
            start.point.x = 0.0
            start.point.y = 0.0
            if not self.is_trajectory_clear(self.latest_map, self.map_info, start.point, msg.point):
                self.get_logger().warn("⚠️ Obstacol pe traiectorie. Caut un punct alternativ...")
                alt_point = self.find_alternative_goal(self.latest_map, self.map_info, start.point)
                if alt_point:
                    self.get_logger().info(f"✅ Punct alternativ ales: ({alt_point.x:.2f}, {alt_point.y:.2f})")
                    # aici poți publica alt_point pe /clicked_point
            else:
                self.get_logger().info("✅ Traiectorie liberă către punctul ales")

    def is_trajectory_clear(self, map_data, map_info, start, goal):
        map_array = np.array(map_data, dtype=np.int8).reshape((map_info.height, map_info.width))

        def world_to_map(x, y):
            mx = int((x - map_info.origin.position.x) / map_info.resolution)
            my = int((y - map_info.origin.position.y) / map_info.resolution)
            return mx, my

        sx, sy = world_to_map(start.x, start.y)
        gx, gy = world_to_map(goal.x, goal.y)

        for mx, my in bresenham(sx, sy, gx, gy):
            if 0 <= mx < map_info.width and 0 <= my < map_info.height:
                if map_array[my][mx] == 100:
                    return False
        return True

    def find_alternative_goal(self, map_data, map_info, start):
        map_array = np.array(map_data, dtype=np.int8).reshape((map_info.height, map_info.width))
        free_space = np.where(map_array == 0)
        if len(free_space[0]) == 0:
            return None

        def map_to_world(mx, my):
            x = mx * map_info.resolution + map_info.origin.position.x
            y = my * map_info.resolution + map_info.origin.position.y
            return x, y

        min_dist = float('inf')
        best_point = None
        for my, mx in zip(free_space[0], free_space[1]):
            wx, wy = map_to_world(mx, my)
            dist = np.hypot(wx - start.x, wy - start.y)
            if dist < min_dist:
                min_dist = dist
                best_point = PointStamped()
                best_point.point.x = wx
                best_point.point.y = wy

        return best_point.point if best_point else None

def main(args=None):
    rclpy.init(args=args)
    node = MapAnalyzer()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
