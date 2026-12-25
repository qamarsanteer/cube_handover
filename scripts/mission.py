"""مهمة youBot1 للمكعبات الأربعة. youBot2 بيرد على /handover بكلمة delivered."""
import json
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, String

SLOTS_Y = [1.2, 1.4, 1.6, 1.8]   # أماكن المكعبات (الألوان مجهولة)
ZONE_Y = {'yellow': -0.9, 'red': -0.3, 'blue': 0.3, 'green': 0.9}


def classify(r, g, b):
    top = max(r, g, b)
    if top < 80:
        return 'none'
    high = [c > 0.6 * top for c in (r, g, b)]
    names = {(True, True, False): 'yellow', (True, False, False): 'red',
             (False, True, False): 'green', (False, False, True): 'blue'}
    return names.get(tuple(high), 'none')


def main():
    rclpy.init()
    node = rclpy.create_node('mission')
    log = node.get_logger().info
    state = {'pose': 0, 'done': False, 'plan': None, 'img': None, 'delivered': False}

    def spin():
        rclpy.spin_once(node, timeout_sec=0.1)

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(
        String, '/color_plan',
        lambda m: state.update(plan=json.loads(m.data)['plan']), latched)
    node.create_subscription(
        Point, '/youBot1/pose',
        lambda m: state.update(pose=state['pose'] + 1), 10)
    node.create_subscription(
        String, '/youBot1/goto_done',
        lambda m: state.update(done=True), 10)
    node.create_subscription(
        String, '/handover',
        lambda m: state.update(delivered=True) if m.data == 'delivered'
        else None, 10)
    handover = node.create_publisher(String, '/handover', 10)
    turn_pub = node.create_publisher(Float64, '/youBot1/turn', 1)
    pubs = {
        'goto': node.create_publisher(Point, '/youBot1/goto', 1),
        'arm': node.create_publisher(String, '/youBot1/arm_pose', 1),
        'grip': node.create_publisher(String, '/youBot1/gripper', 1),
    }

    def wait(n):  # كل رسالة pose = لحظة ثابتة من وقت المحاكاة
        end = state['pose'] + n
        while state['pose'] < end:
            spin()

    def send(key, value, n):
        log(f'{key}: {value}')
        state['done'] = False
        pubs[key].publish(String(data=value))
        while not state['done']:
            spin()

    def goto(x, y):
        log(f'goto ({x}, {y})')
        state['done'] = False
        pubs['goto'].publish(Point(x=x, y=y, z=0.0))
        while not state['done']:
            spin()
        wait(3)

    def turn(deg):
        log(f'turn {deg}')
        state['done'] = False
        turn_pub.publish(Float64(data=deg))
        while not state['done']:
            spin()
        wait(3)

    def read_color():
        state['img'] = None
        while state['img'] is None:
            spin()
        m = state['img']
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 4)
        cy, cx = m.height // 2, m.width // 2
        b, g, r = img[cy - 4:cy + 4, cx - 4:cx + 4, :3].mean(axis=(0, 1))
        return classify(r, g, b)

    log('waiting for /color_plan ...')
    while state['plan'] is None \
            or any(p.get_subscription_count() == 0 for p in pubs.values()) \
            or turn_pub.get_subscription_count() == 0 \
            or node.count_publishers('/youBot1/goto_done') == 0:
        spin()
    node.create_subscription(
        Image, '/youBot1/camera/image_color',
        lambda m: state.update(img=m), qos_profile_sensor_data)

    for number, step in enumerate(state['plan'], 1):
        wanted, zone = step['cube'], step['zone']
        log(f'=== {number}) {wanted} cube -> {zone} zone ===')

        # 1) البحث والالتقاط
        send('arm', 'reset', 200)
        for y in SLOTS_Y:
            goto(-3.6, y)
            seen = read_color()
            log(f'camera sees {seen}')
            if seen == wanted:
                break
        else:
            sys.exit(f'{wanted} cube not found')
        send('grip', 'open', 60)
        send('arm', 'front_plate', 200)
        send('arm', 'front_floor', 80)
        send('grip', 'close', 60)
        send('arm', 'front_plate', 80)

        # 2) تسليم على المنصة
        goto(-3.6, 0.0)
        goto(-1.35, 0.0)
        send('arm', 'front_platform', 80)
        send('grip', 'open', 60)
        send('arm', 'front_plate', 80)
        state['delivered'] = False
        goto(-1.6, 0.0)
        handover.publish(String(data='on_platform'))

        # 3) للطرف التاني وهو فاضي
        goto(-1.6, -1.6)
        goto(1.6, -1.6)
        goto(1.6, 0.0)
        turn(180.0)
        log('waiting for youBot2 (delivered) ...')
        while not state['delivered']:
            spin()

        # 4) أخذ المكعب ووضعه بمنطقته
        send('grip', 'open', 60)
        goto(1.35, 0.0)
        send('arm', 'front_platform', 80)
        send('grip', 'close', 60)
        send('arm', 'front_plate', 80)
        goto(1.7, 0.0)
        turn(0.0)
        goto(2.6, ZONE_Y[zone])
        send('arm', 'front_floor', 80)
        send('grip', 'open', 60)
        send('arm', 'front_plate', 80)

        # 5) الرجوع فاضي
        goto(1.6, 0.0)
        goto(1.6, -1.6)
        goto(-1.6, -1.6)
        goto(-1.6, 0.0)
        goto(-3.6, 0.0)

    log('all four cubes done')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
