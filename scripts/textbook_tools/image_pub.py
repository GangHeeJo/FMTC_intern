#!/usr/bin/env python3
"""image_pub: 그림 파일 한 장을 카메라처럼 계속 보내는 시험용 영상 노드(교재 10장).

카메라 없이 영상 토픽의 빠르기·크기·기록을 연습할 때 쓴다. usb_cam(S1 launch)과 같은 모양의
sensor_msgs/Image(rgb8)를 보낸다. 영상 내용은 늘 같으므로 차선 인식 결과는 바뀌지 않는다.

    python3 image_pub.py                                   # 차선 카메라처럼: /cam_lane/image_raw, 320×240, 30 Hz
    python3 image_pub.py --topic /cam_front/image_raw --width 640 --height 480
    python3 image_pub.py --png 내그림.png --hz 15

그림 크기가 --width/--height와 다르면 그 크기로 늘이거나 줄인다. 그림을 주지 않으면 교재 11장의
시험 그림(docs/textbook/ch11_exercise/hw_manual_frame.png)을 쓴다.
"""
import argparse
import os
import sys

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PNG = os.path.join(HERE, '..', '..', 'docs', 'textbook', 'ch11_exercise', 'hw_manual_frame.png')


class ImagePub(Node):
    def __init__(self, a, rgb):
        super().__init__('image_pub')
        self.pub = self.create_publisher(Image, a.topic, 10)    # usb_cam과 같은 QoS(신뢰성, 깊이 10)
        h, w = rgb.shape[:2]
        self.msg = Image()
        self.msg.header.frame_id = a.frame_id
        self.msg.height, self.msg.width = h, w
        self.msg.encoding = 'rgb8'
        self.msg.is_bigendian = 0
        self.msg.step = w * 3
        self.msg.data = rgb.tobytes()
        self.create_timer(1.0 / a.hz, self.on_timer)
        self.get_logger().info(f'{a.topic}: {w}x{h} rgb8, {a.hz:g} Hz, {len(self.msg.data)} bytes/frame')

    def on_timer(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--png', default=DEFAULT_PNG)
    ap.add_argument('--topic', default='/cam_lane/image_raw')
    ap.add_argument('--width', type=int, default=320)
    ap.add_argument('--height', type=int, default=240)
    ap.add_argument('--hz', type=float, default=30.0)
    ap.add_argument('--frame-id', default='default_cam')
    a, ros_args = ap.parse_known_args()
    bgr = cv2.imread(a.png, cv2.IMREAD_COLOR)
    if bgr is None:
        print(f'그림을 읽지 못함: {a.png}', file=sys.stderr)
        return 1
    if bgr.shape[1] != a.width or bgr.shape[0] != a.height:
        bgr = cv2.resize(bgr, (a.width, a.height), interpolation=cv2.INTER_LINEAR)
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = ImagePub(a, rgb)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C로 끌 때 조용히 끝냄
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
