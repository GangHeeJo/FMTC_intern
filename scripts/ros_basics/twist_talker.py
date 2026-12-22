#!/usr/bin/env python3
"""twist_talker: ROS 2 첫 발행 노드(교재 6장). 0.5초마다 Twist 메시지를 /cmd_demo로 보낸다.

    python3 twist_talker.py
    python3 twist_talker.py --ros-args -p speed:=0.3 -p topic:=/cmd_try

S1의 약속대로 linear.x는 속도 명령(-1~1), angular.z는 조향 명령 STN(-1000~1000, +는 왼쪽)이다.
조향은 0에서 시작해 보낼 때마다 100씩 커지고, 500을 넘으면 -500으로 돌아간다.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class TwistTalker(Node):
    def __init__(self):
        super().__init__('twist_talker')
        self.declare_parameter('topic', '/cmd_demo')
        self.declare_parameter('speed', 0.5)
        self.declare_parameter('period_s', 0.5)
        topic = self.get_parameter('topic').value
        self.speed = float(self.get_parameter('speed').value)
        self.pub = self.create_publisher(Twist, topic, 10)
        self.stn = 0.0
        self.create_timer(float(self.get_parameter('period_s').value), self.on_timer)
        self.get_logger().info(f'publishing Twist on {topic}')

    def on_timer(self):
        msg = Twist()
        msg.linear.x = self.speed
        msg.angular.z = self.stn
        self.pub.publish(msg)
        self.get_logger().info(f'sent linear.x={msg.linear.x:.2f} angular.z={msg.angular.z:+.0f}')
        self.stn = self.stn + 100.0 if self.stn < 500.0 else -500.0


def main():
    rclpy.init()
    node = TwistTalker()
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
