import math

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64

from geometry_msgs.msg import Point
from std_msgs.msg import String

from cube_handover.base_driver import BaseDriver, R

# arm2, arm3, arm4, arm5 (values from the official Webots youBot controller)
ARM_POSES = {
    'reset': (1.57, -2.635, 1.78, 0.0),
    'front_floor': (-0.97, -1.55, -0.61, 0.0),
    'front_plate': (-0.62, -0.98, -1.53, 0.0),
    'front_box': (0.0, -0.77, -1.21, 0.0),
    'front_platform': (-0.54, -1.37, -1.23, 0.0),
    'back_plate_high': (0.678, 0.682, 1.74, 0.0),
    'back_plate_low': (0.92, 0.42, 1.78, 0.0),
}
FINGER_OPEN = 0.025
FINGER_CLOSED = 0.0

# start positions of the robots in the world file (x, y)
START = {'youBot1': (-3.6, -1.8), 'youBot2': (0.0, 0.0)}
ROT = (1, -1, 1, -1)
K = 0.228 + 0.158
SIDES = (1, -1, -1, 1)

V_MAX = 0.3    # m/s
V_MIN = 0.03   # m/s
KP = 1.5
TOL = 0.01     # m


class YoubotDriver(BaseDriver):
    """Wheels + arm + gripper + odometry + go-to-point (no GPS needed)."""

    def init(self, webots_node, properties):
        super().init(webots_node, properties)
        name = self.robot.getName()
        timestep = int(self.robot.getBasicTimeStep())

        self.arm = [self.robot.getDevice(f'arm{i}') for i in range(1, 6)]
        for m in self.arm:
            m.setVelocity(0.5)
        self.fingers = [self.robot.getDevice('finger::left'),
                        self.robot.getDevice('finger::right')]
        self.set_pose('reset')
        self.set_gripper(True)

        self.sensors = [self.robot.getDevice(f'wheel{i}sensor')
                        for i in range(1, 5)]
        self.odom_ok = all(s is not None for s in self.sensors)
        if self.odom_ok:
            for s in self.sensors:
                s.enable(timestep)
        else:
            self.node.get_logger().warn('no wheel sensors: goto disabled')
        self.x, self.y = START.get(name, (0.0, 0.0))
        self.prev = None
        self.target = None
        self.tick = 0
        self.yaw = 0.0
        self.target_yaw = None

        self.pose_pub = self.node.create_publisher(Point, f'/{name}/pose', 1)
        self.done_pub = self.node.create_publisher(
            String, f'/{name}/goto_done', 1)
        self.node.create_subscription(
            Point, f'/{name}/goto', self.on_goto, 1)
        self.node.create_subscription(
            Float64, f'/{name}/turn', self.on_turn, 1)
        self.node.create_subscription(
            String, f'/{name}/arm_pose', self.on_pose, 1)
        self.node.create_subscription(
            String, f'/{name}/gripper', self.on_gripper, 1)

    def set_pose(self, pose):
        self.arm[0].setPosition(0.0)  # arm faces forward
        goal = ARM_POSES[pose]
        old = getattr(self, 'q', None)
        d = [abs(g - o) for g, o in zip(goal, old)] if old else [1.0] * 4
        biggest = max(d) or 1.0
        for motor, pos, di in zip(self.arm[1:], goal, d):
            motor.setVelocity(max(0.01, 0.5 * di / biggest))
            motor.setPosition(pos)
        self.q = goal
        self.busy = self.robot.getTime() + 0.3 + max(
            di / mo.getVelocity() for mo, di in zip(self.arm[1:], d))

    def set_gripper(self, open_):
        self.busy = self.robot.getTime() + 1.2
        for f in self.fingers:
            f.setPosition(FINGER_OPEN if open_ else FINGER_CLOSED)

    def on_pose(self, msg):
        if msg.data in ARM_POSES:
            self.set_pose(msg.data)
        else:
            self.node.get_logger().warn(f'unknown pose: {msg.data}')

    def on_gripper(self, msg):
        if msg.data in ('open', 'close'):
            self.set_gripper(msg.data == 'open')
        else:
            self.node.get_logger().warn(f'unknown command: {msg.data}')

    def on_goto(self, msg):
        self.target = (msg.x, msg.y)

    def on_turn(self, msg):
        self.target_yaw = math.radians(msg.data)

    def update_odometry(self):
        vals = [s.getValue() for s in self.sensors]
        if any(math.isnan(v) for v in vals):
            return False
        if self.prev is not None:
            d = [v - p for v, p in zip(vals, self.prev)]
            bx = R / 4.0 * sum(d)
            by = R / 4.0 * sum(s * di for s, di in zip(SIDES, d))
            dyaw = R / (4.0 * K) * sum(s * di for s, di in zip(ROT, d))
            mid = self.yaw + dyaw / 2.0
            self.x += math.cos(mid) * bx - math.sin(mid) * by
            self.y += math.sin(mid) * bx + math.cos(mid) * by
            self.yaw += dyaw
        self.prev = vals
        return True

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)
        busy = getattr(self, 'busy', None)
        if busy is not None and self.robot.getTime() >= busy:
            self.busy = None
            self.done_pub.publish(String(data='reached'))
        ok = self.odom_ok and self.update_odometry()
        if ok:
            self.tick += 1
            if self.tick % 5 == 0:
                p = Point()
                p.x, p.y, p.z = self.x, self.y, math.degrees(self.yaw)
                self.pose_pub.publish(p)

        vx, vy, wz = self.cmd.linear.x, self.cmd.linear.y, 0.0
        if self.robot.getTime() - self.last > 0.5:
            vx, vy = 0.0, 0.0

        if ok and self.target_yaw is not None:
            err = self.target_yaw - self.yaw
            vx, vy = 0.0, 0.0
            if abs(err) < 0.01:
                self.target_yaw = None
                self.done_pub.publish(String(data='reached'))
            else:
                wz = math.copysign(max(0.05, min(0.6, abs(err))), err)
        elif ok and self.target is not None:
            ex = self.target[0] - self.x
            ey = self.target[1] - self.y
            dist = math.hypot(ex, ey)
            if dist < TOL:
                self.target = None
                self.cmd = Twist()
                vx, vy = 0.0, 0.0
                self.done_pub.publish(String(data='reached'))
            else:
                speed = max(V_MIN, min(V_MAX, KP * dist))
                wx, wy = speed * ex / dist, speed * ey / dist
                c, sn = math.cos(self.yaw), math.sin(self.yaw)
                vx, vy = c * wx + sn * wy, -sn * wx + c * wy

        for wheel, side, rot in zip(self.wheels, SIDES, ROT):
            wheel.setVelocity((vx + side * vy + rot * K * wz) / R)
