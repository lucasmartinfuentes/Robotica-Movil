#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
from geometry_msgs.msg import Pose


class Cliente(Node):

    def __init__(self):
        super().__init__('cliente')
        self.get_logger().info('cliente iniciado')
        self.explore_pub = self.create_publisher(Empty, '/explore', 10)
        self.create_subscription(Pose, '/displacement', self.disp_cb, 10)
        self.empezo = False
        self.create_timer(1.0, self.partir) #hasta q explorer responda

    def partir(self):
        if not self.empezo:
            self.explore_pub.publish(Empty())

    def disp_cb(self, msj):
        self.empezo = True
        self.explore_pub.publish(Empty())


def main():
    rclpy.init()
    node = Cliente()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
