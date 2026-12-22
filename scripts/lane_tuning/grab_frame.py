#!/usr/bin/env python3
"""grab_frame: 카메라 토픽에서 영상 한 장을 받아 그림 파일로 저장한다(교재 11장).

사용(카메라 노드가 떠 있는 상태, 워크스페이스를 source한 터미널):
    python3 grab_frame.py                       # /cam_lane/image_raw → frame.png
    python3 grab_frame.py --out straight.png --size 640x480

--size를 주면 lane_trace처럼 그 크기로 늘려서 저장한다(기본 640x480, 0이면 받은 크기 그대로).
"""
import argparse
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', default='/cam_lane/image_raw')
    ap.add_argument('--out', default='frame.png')
    ap.add_argument('--size', default='640x480')
    ap.add_argument('--timeout', type=float, default=5.0)
    a = ap.parse_args()

    rclpy.init()
    node = Node('grab_frame')
    bridge = CvBridge()
    got = {}

    def cb(msg):
        if 'img' not in got:
            got['img'] = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            got['info'] = f'{msg.width}x{msg.height} {msg.encoding}'

    node.create_subscription(Image, a.topic, cb, qos_profile_sensor_data)
    t0 = time.time()
    while 'img' not in got and time.time() - t0 < a.timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if 'img' not in got:
        raise SystemExit(f'{a.timeout:.0f}초 동안 {a.topic}에서 영상을 받지 못함')
    img = got['img']
    if a.size != '0':
        w, h = (int(v) for v in a.size.split('x'))
        img = cv2.resize(img, (w, h), interpolation=cv2.INTER_LINEAR)
    cv2.imwrite(a.out, img)
    print(f'받음: {got["info"]} → 저장: {a.out} ({img.shape[1]}x{img.shape[0]})')


if __name__ == '__main__':
    main()
