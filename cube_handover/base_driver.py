import rclpy
from geometry_msgs.msg import Twist

R = 0.05  # نصف قطر العجلة


class BaseDriver:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.wheels = [self.robot.getDevice(f'wheel{i}') for i in range(1, 5)]
        for w in self.wheels:
            w.setPosition(float('inf'))  # تحكم بالسرعة
            w.setVelocity(0.0)
        self.cmd = Twist()
        self.last = 0.0
        name = self.robot.getName()
        rclpy.init(args=None)
        self.node = rclpy.create_node(name + '_base')
        self.node.create_subscription(
            Twist, f'/{name}/cmd_vel', self.on_cmd, 1)

    def on_cmd(self, msg):
        self.cmd = msg
        self.last = self.robot.getTime()

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        x, y = self.cmd.linear.x, self.cmd.linear.y
        if self.robot.getTime() - self.last > 0.5:  # ما في أوامر: وقف
            x, y = 0.0, 0.0
        for wheel, side in zip(self.wheels, [1, -1, -1, 1]):
            wheel.setVelocity((x + side * y) / R)