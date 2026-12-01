#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from geometry_msgs.msg import Pose


class ExploreClient(Node):
    def __init__(self):
        super().__init__('explore_client')
        self.pub = self.create_publisher(Empty, '/explore', 10)
        self.create_subscription(Pose, '/displacement', self.displacement_cb, 10)
        self.ultimo = 0.0
        self.create_timer(1.0, self.timer_cb)

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def pedir(self):
        self.pub.publish(Empty())
        self.ultimo = self.ahora()

    def timer_cb(self):
        if self.ahora() - self.ultimo > 5.0:
            self.pedir()

    def displacement_cb(self, msg):
        self.pedir()


def main():
    rclpy.init()
    rclpy.spin(ExploreClient())