import json

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import String


class MatrixReader(Node):
    """يمشي الروبوت الأول فوق المربعات الثمانية ويبني خطة النقل."""

    def __init__(self):
        super().__init__('matrix_reader')
        self.declare_parameter('speed', 0.05)         # م/ث
        self.declare_parameter('stable_frames', 4)    # عدد الصور لتثبيت القراءة
        self.declare_parameter('timeout', 90.0)       # ثواني (أمان)
        self.speed = self.get_parameter('speed').value
        self.stable_n = self.get_parameter('stable_frames').value
        self.timeout = self.get_parameter('timeout').value

        self.colors = []       # الألوان المقروءة بالترتيب
        self.in_gap = True     # فوق الأرضية البيضاء بين المربعات
        self.candidate = None
        self.count = 0
        self.done = False
        self.t0 = self.get_clock().now()

        self.cmd_pub = self.create_publisher(Twist, '/youBot1/cmd_vel', 1)

        # latched: أي نود بتبدأ لاحقاً بتستلم الخطة
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.plan_pub = self.create_publisher(String, '/color_plan', latched)

        self.create_subscription(
            Image, '/youBot1/camera/image_color',
            self.on_image, qos_profile_sensor_data)
        self.create_timer(0.1, self.drive)

    def drive(self):
        if self.done:
            return
        elapsed = (self.get_clock().now() - self.t0).nanoseconds / 1e9
        if elapsed > self.timeout:
            self.done = True
            self.cmd_pub.publish(Twist())
            self.get_logger().warn(
                f'انتهى الوقت وما انقرت غير {len(self.colors)} مربعات: '
                f'{self.colors}')
            return
        cmd = Twist()
        cmd.linear.y = self.speed
        self.cmd_pub.publish(cmd)

    def on_image(self, msg):
        if self.done:
            return
        # الصورة bgra8
        img = np.frombuffer(msg.data, np.uint8).reshape(
            msg.height, msg.width, 4)
        cy, cx = msg.height // 2, msg.width // 2
        b, g, r = img[cy - 5:cy + 5, cx - 5:cx + 5, :3].mean(axis=(0, 1))
        color = self.classify(r, g, b)

        # تثبيت القراءة: لازم نفس اللون لعدة صور متتالية
        if color == self.candidate:
            self.count += 1
        else:
            self.candidate = color
            self.count = 1
        if self.count != self.stable_n:
            return

        if color == 'none':
            self.in_gap = True
        elif self.in_gap:               # انتقال: أبيض -> لون = مربع جديد
            self.in_gap = False
            self.colors.append(color)
            self.get_logger().info(
                f'المربع {len(self.colors)}: {color} '
                f'(r={r:.0f} g={g:.0f} b={b:.0f})')
            if len(self.colors) == 8:
                self.finish()

    def classify(self, r, g, b):
        if r > 150 and g > 150 and b < 100:
            return 'yellow'
        if r > 150 and g < 100 and b < 100:
            return 'red'
        if g > 150 and r < 100 and b < 100:
            return 'green'
        if b > 150 and r < 100 and g < 100:
            return 'blue'
        return 'none'   # أرضية بيضاء أو لون غير واضح

    def finish(self):
        self.done = True
        self.cmd_pub.publish(Twist())    # وقف
        cubes, zones = self.colors[:4], self.colors[4:]
        plan = [{'cube': c, 'zone': z} for c, z in zip(cubes, zones)]
        out = String()
        out.data = json.dumps({'matrix': self.colors, 'plan': plan})
        self.plan_pub.publish(out)
        for i, p in enumerate(plan, 1):
            self.get_logger().info(
                f'{i}) المكعب {p["cube"]} -> المنطقة {p["zone"]}')


def main():
    rclpy.init()
    rclpy.spin(MatrixReader())


if __name__ == '__main__':
    main()
