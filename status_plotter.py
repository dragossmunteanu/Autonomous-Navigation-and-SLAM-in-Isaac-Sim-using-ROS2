import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry, OccupancyGrid
import numpy as np
import cv2
import time
import matplotlib.pyplot as plt
from threading import Thread
from collections import deque

class StatusPlotter(Node):
    def __init__(self):
        super().__init__('status_plotter')

        self.create_subscription(PointStamped, '/clicked_point', self.clicked_point_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)

        self.goal = None
        self.current_pose = None
        self.current_twist = None
        self.latest_map = None

        self.times = deque(maxlen=300)
        self.xs = deque(maxlen=300)
        self.ys = deque(maxlen=300)
        self.vxs = deque(maxlen=300)
        self.vzs = deque(maxlen=300)

        self.start_time = time.time()

        self.plot_thread = Thread(target=self.plot_loop)
        self.plot_thread.daemon = True
        self.plot_thread.start()

        self.get_logger().info("📊 StatusPlotter activ — poziție și viteză live în grafice.")

    def clicked_point_callback(self, msg):
        self.goal = msg.point

    def odom_callback(self, msg):
        self.current_pose = msg.pose.pose
        self.current_twist = msg.twist.twist

        t = time.time() - self.start_time
        self.times.append(t)
        self.xs.append(self.current_pose.position.x)
        self.ys.append(self.current_pose.position.y)
        self.vxs.append(self.current_twist.linear.x)
        self.vzs.append(self.current_twist.angular.z)

    def map_callback(self, msg):
        self.latest_map = msg

        width = msg.info.width
        height = msg.info.height
        data = np.array(msg.data, dtype=np.int8).reshape((height, width))

        img = np.zeros_like(data, dtype=np.uint8)
        img[data == 0] = 254
        img[data == 100] = 0
        img[data == -1] = 205

        timestamp = int(time.time())
        from PIL import Image
        img = Image.fromarray(img)
        img = img.transpose(Image.FLIP_TOP_BOTTOM)
        img.save(f"map_{timestamp}.png")

    def plot_loop(self):
        plt.ion()
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8))
        while True:
            if self.times:
                ax1.clear()
                ax2.clear()

                ax1.plot(self.times, self.xs, label='X [m]')
                ax1.plot(self.times, self.ys, label='Y [m]')
                ax1.set_ylabel('Poziție')
                ax1.set_title('Poziția robotului în timp')
                ax1.legend()
                ax1.grid()

                ax2.plot(self.times, self.vxs, label='Viteza liniară [m/s]')
                ax2.plot(self.times, self.vzs, label='Viteza unghiulară [rad/s]')
                ax2.set_ylabel('Viteză')
                ax2.set_title('Viteza robotului în timp')
                ax2.legend()
                ax2.grid()

                plt.pause(0.01)


def main(args=None):
    rclpy.init(args=args)
    node = StatusPlotter()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
