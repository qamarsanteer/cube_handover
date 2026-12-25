import json

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import String

LANE_X = -3.6        # robot x while scanning (camera looks 0.4 m ahead)
SCAN_START_Y = 0.9
SCAN_END_Y = 2.1
FRAME_DT = 0.1       # camera period in simulation seconds


class CubeFinder(Node):
    """Scan the cube row with the camera and publish /cube_positions."""

    def __init__(self):
        super().__init__('cube_finder')
        self.declare_parameter('speed', 0.05)
        self.declare_parameter('stable_frames', 3)
        self.speed = self.get_parameter('speed').value
        self.stable_n = self.get_parameter('stable_frames').value
        self.lag = (self.stable_n - 0.5) * FRAME_DT * self.speed

        self.state = 'wait_pose'
        self.pos = None
        self.found = {}
        self.in_gap = True
        self.candidate = None
        self.count = 0
        self.run_color = None
        self.run_start = None
        self.ticks = 0

        self.cmd_pub = self.create_publisher(Twist, '/youBot1/cmd_vel', 1)
        self.goto_pub = self.create_publisher(Point, '/youBot1/goto', 1)
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.out_pub = self.create_publisher(String, '/cube_positions', latched)

        self.create_subscription(Point, '/youBot1/pose', self.on_pose, 1)
        self.create_subscription(
            String, '/youBot1/goto_done', self.on_done, 1)
        self.create_subscription(
            Image, '/youBot1/camera/image_color',
            self.on_image, qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)

    def send_goto(self):
        p = Point()
        p.x, p.y = LANE_X, SCAN_START_Y
        self.goto_pub.publish(p)

    def on_pose(self, msg):
        self.pos = (msg.x, msg.y)
        if self.state == 'wait_pose':
            self.state = 'go_start'
            self.get_logger().info('going to scan start')
            self.send_goto()

    def on_done(self, msg):
        if self.state == 'go_start':
            self.state = 'scan'
            self.get_logger().info('scanning cubes')

    def tick(self):
        self.ticks += 1
        if self.state == 'go_start' and self.ticks % 20 == 0:
            self.send_goto()   # re-send in case the first one was missed
        elif self.state == 'scan':
            if self.pos is not None and self.pos[1] > SCAN_END_Y:
                self.finish()
                return
            cmd = Twist()
            cmd.linear.y = self.speed
            self.cmd_pub.publish(cmd)

    def on_image(self, msg):
        if self.state != 'scan' or self.pos is None:
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.width, 4)
        cy, cx = msg.height // 2, msg.width // 2
        b, g, r = img[cy - 5:cy + 5, cx - 5:cx + 5, :3].mean(axis=(0, 1))
        color = self.classify(r, g, b)

        if color == self.candidate:
            self.count += 1
        else:
            self.candidate = color
            self.count = 1
        if self.count != self.stable_n:
            return

        y = self.pos[1]
        if color == 'none':
            if not self.in_gap and self.run_color is not None:
                center = (self.run_start + y) / 2.0 - self.lag
                self.found[self.run_color] = round(center, 3)
                self.get_logger().info(
                    f'cube {self.run_color}: y={center:.3f}')
                self.run_color = None
            self.in_gap = True
        elif self.in_gap:
            self.in_gap = False
            self.run_color = color
            self.run_start = y

    def classify(self, r, g, b):
        if r > 150 and g > 150 and b < 100:
            return 'yellow'
        if r > 150 and g < 100 and b < 100:
            return 'red'
        if g > 150 and r < 100 and b < 100:
            return 'green'
        if b > 150 and r < 100 and g < 100:
            return 'blue'
        return 'none'

    def finish(self):
        self.state = 'done'
        self.cmd_pub.publish(Twist())
        if len(self.found) < 4:
            self.get_logger().warn(f'only found {self.found}')
        out = String()
        out.data = json.dumps({'x': LANE_X, 'y': self.found})
        self.out_pub.publish(out)
        self.get_logger().info(f'cube positions: {out.data}')


def main():
    rclpy.init()
    rclpy.spin(CubeFinder())


if __name__ == '__main__':
    main()
