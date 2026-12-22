#!/usr/bin/env python3
"""twist_listener: ROS 2 첫 구독 노드(교재 6장). /cmd_demo의 Twist를 받아, serial_sender가
아두이노로 보낼 줄("TH:.. STN:..")로 바꿔 화면에 찍는다(실제로 보내지는 않음).

    python3 twist_listener.py
    python3 twist_listener.py --ros-args -p topic:=/cmd_out -p th_scale:=450

바꾸는 규칙은 serial_sender.py의 on_cmd와 같다: TH = round(linear.x × th_scale)(|linear.x| < 0.05면 0),
STN = round(angular.z)를 ±1000으로 자르고 |STN| < 50이면 0.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class TwistListener(Node):
    def __init__(self):
        super().__init__('twist_listener')
        self.declare_parameter('topic', '/cmd_demo')
        self.declare_parameter('th_scale', 1000)
        topic = self.get_parameter('topic').value
        self.th_scale = int(self.get_parameter('th_scale').value)
        self.create_subscription(Twist, topic, self.on_msg, 10)
        self.get_logger().info(f'listening on {topic}, th_scale={self.th_scale}')

    def on_msg(self, msg: Twist):
        lin = max(-1.0, min(1.0, float(msg.linear.x)))
        th = 0 if abs(lin) < 0.05 else int(round(lin * self.th_scale))
        stn = max(-1000, min(1000, int(round(float(msg.angular.z)))))
        if abs(stn) < 50:
            stn = 0
        self.get_logger().info(f'got linear.x={msg.linear.x:.2f} angular.z={msg.angular.z:+.0f} -> "TH:{th} STN:{stn}"')


def main():
    rclpy.init()
    node = TwistListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
