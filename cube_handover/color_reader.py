import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class ColorReader(Node):
    def __init__(self):
        super().__init__('color_reader')
        self.last = None
        self.create_subscription(
            Image, '/youBot1/camera/image_color',
            self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        # الصورة bgra8: أربع قيم لكل بكسل
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 4)
        cy, cx = msg.height // 2, msg.width // 2
        b, g, r = img[cy-5:cy+5, cx-5:cx+5, :3].mean(axis=(0, 1))
        color = self.classify(r, g, b)
        if color != self.last:
            self.get_logger().info(
                f'{color}  (r={r:.0f} g={g:.0f} b={b:.0f})')
            self.last = color

    def classify(self, r, g, b):
        high = (r > 150, g > 150, b > 150)
        names = {
            (True, True, False): 'yellow',
            (True, False, False): 'red',
            (False, True, False): 'green',
            (False, False, True): 'blue',
        }
        return names.get(high, 'none')


def main():
    rclpy.init()
    rclpy.spin(ColorReader())