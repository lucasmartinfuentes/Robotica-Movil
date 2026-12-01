#!/usr/bin/env python3
import rclpy
import math
import random
from rclpy.node import Node
from std_msgs.msg import Empty
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, Pose
from tf_transformations import euler_from_quaternion, quaternion_from_euler


class Explorer(Node):

    def __init__(self):
        super().__init__('explorer')
        self.get_logger().info('explorer iniciado')
        self.create_subscription(Empty, '/explore', self.explore_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.disp_pub = self.create_publisher(Pose, '/displacement', 10)

        self.ranges = None
        self.pose = None
        self.inicio = None
        self.mov = None #avanzar o girar
        self.sentido = 1
        self.ultimo = None
        self.lado = random.choice([1, -1]) #mano izq o der

    def scan_cb(self, msj):
        self.ranges = msj.ranges

    def explore_cb(self, msj):
        if self.mov is not None or self.ranges is None or self.pose is None:
            return
        self.inicio = self.pose
        distancia_min = min(self.ranges)
        if self.ultimo == 'avanzar': #mira al lado de la pared
            self.mov = 'girar'
            self.sentido = self.lado
            self.ultimo = 'mirar'
        elif self.ultimo == 'mirar' and distancia_min > 0.6: #hay pasada
            self.mov = 'avanzar'
            self.ultimo = 'avanzar'
        elif self.ultimo == 'mirar': #no hay, vuelve
            self.mov = 'girar'
            self.sentido = -self.lado
            self.ultimo = 'volver'
        elif distancia_min < 0.45: #pared cerca
            self.mov = 'girar'
            self.sentido = -self.lado
            self.ultimo = 'pared'
        else:
            self.mov = 'avanzar'
            self.ultimo = 'avanzar'
        self.get_logger().info('%s, min=%.2f' % (self.mov, distancia_min))

    def odom_cb(self, msj):
        x = msj.pose.pose.position.x
        y = msj.pose.pose.position.y
        qx = msj.pose.pose.orientation.x
        qy = msj.pose.pose.orientation.y
        qz = msj.pose.pose.orientation.z
        qw = msj.pose.pose.orientation.w
        roll, pitch, yaw = euler_from_quaternion([qx, qy, qz, qw])
        self.pose = (x, y, yaw)
        if self.mov is None:
            return

        x0, y0, yaw0 = self.inicio
        vel = Twist()
        if self.mov == 'avanzar':
            distancia = math.hypot(x - x0, y - y0)
            if distancia < 0.2:
                vel.linear.x = 0.15
                self.cmd_pub.publish(vel)
            else:
                self.terminar(distancia, 0.0)
        else:
            giro = yaw - yaw0
            giro = math.atan2(math.sin(giro), math.cos(giro))
            if abs(giro) < math.pi / 2:
                vel.angular.z = 0.75 * self.sentido
                self.cmd_pub.publish(vel)
            else:
                self.terminar(0.0, giro)

    def terminar(self, distancia, giro):
        self.cmd_pub.publish(Twist()) #parar
        msj = Pose()
        msj.position.x = distancia
        q = quaternion_from_euler(0.0, 0.0, giro)
        msj.orientation.x = q[0]
        msj.orientation.y = q[1]
        msj.orientation.z = q[2]
        msj.orientation.w = q[3]
        self.disp_pub.publish(msj)
        self.mov = None


def main():
    rclpy.init()
    node = Explorer()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
