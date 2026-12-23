#!/usr/bin/env python3
# 차선 카메라 사진을 초당 N장(기본 2장) JPEG로 저장. 영상 로스백보다 용량이 수십 분의 1. 사용: frame_saver.py <폴더> [초당 장수]
# 파일 이름 = ROS 시각(초.나노초). 같은 시각의 /cmd_lane, /lane_detected 와 맞춰 볼 수 있다.
import os, sys, time
import cv2, rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

class N(Node):
    def __init__(s, d, hz):
        super().__init__('frame_saver'); s.d = d; s.gap = 1.0 / hz; s.t = 0.0; s.b = CvBridge(); os.makedirs(d, exist_ok=True)
        s.create_subscription(Image, '/cam_lane/image_raw', s.cb, qos_profile_sensor_data)
    def cb(s, m):
        n = time.monotonic()
        if n - s.t < s.gap: return
        s.t = n
        cv2.imwrite('%s/%d.%09d.jpg' % (s.d, m.header.stamp.sec, m.header.stamp.nanosec), s.b.imgmsg_to_cv2(m, 'bgr8'), [cv2.IMWRITE_JPEG_QUALITY, 85])

rclpy.init(); n = N(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 2.0)
try: rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException): pass
