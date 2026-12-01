import math
import os
import numpy as np
from scipy.ndimage import distance_transform_edt
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import Empty
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Pose, PoseArray
from tf_transformations import euler_from_quaternion, quaternion_from_euler
from lab3.sensor_model import LikelihoodFieldModel

N = 2000
SIGMA_D = 0.02
SIGMA_THETA = 0.05
ESCALA = 0.2
CONV_XY = 0.10
CONV_THETA = 0.15


class ParticleFilter(Node):
    def __init__(self):
        super().__init__('particle_filter')
        mapa = os.path.join(get_package_share_directory('lab3'), 'maps', 'mapa.yaml')
        self.model = LikelihoodFieldModel(mapa)

        mapa_img = self.model.map_img
        dist_pared = distance_transform_edt(mapa_img != 0) * self.model.resolution
        filas, cols = np.nonzero((mapa_img == 255) & (dist_pared > 0.18))
        i = np.random.randint(0, len(filas), N)
        res = self.model.resolution
        self.x = (cols[i] + np.random.rand(N)) * res
        self.y = (self.model.height - 1 - filas[i] + np.random.rand(N)) * res
        self.th = np.random.uniform(-np.pi, np.pi, N)

        self.explore_pub = self.create_publisher(Empty, '/explore', 10)
        self.particles_pub = self.create_publisher(PoseArray, '/particles', 10)
        self.create_subscription(Pose, '/displacement', self.displacement_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        self.esperando = 'displacement'
        self.t = 0.0
        self.create_timer(1.0, self.timer_cb)

    def ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def timer_cb(self):
        if self.esperando == 'displacement' and self.ahora() - self.t > 5.0:
            if self.t == 0.0:
                self.publicar()
            self.explore_pub.publish(Empty()); self.t = self.ahora()
            
    def displacement_cb(self, msg):
        q = msg.orientation
        dth = euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
        d = msg.position.x
        self.th = self.th + dth + np.random.normal(0, SIGMA_THETA, N)
        if d > 0:
            d_ruido = d + np.random.normal(0, SIGMA_D, N)
            self.x = self.x + d_ruido * np.cos(self.th)
            self.y = self.y + d_ruido * np.sin(self.th)
        self.esperando = 'scan'
        self.t = self.ahora()

    def scan_cb(self, msg):
        if self.esperando != 'scan' or self.ahora() - self.t < 0.3:
            return
        pesos = self.pesos(msg)
        self.remuestrear(pesos)
        self.publicar()

        x, y, th, sx, sy, sth = self.estimar()
        self.get_logger().info(f'media=({x:.2f}, {y:.2f}, {math.degrees(th):.0f}°) '
                               f'desv=({sx:.2f}, {sy:.2f} m, {math.degrees(sth):.0f}°)')
        if sx < CONV_XY and sy < CONV_XY and sth < CONV_THETA:
            self.esperando = 'listo'
            print(f'ROBOT LOCALIZADO: x={x:.3f} m, y={y:.3f} m, theta={math.degrees(th):.1f}°', flush=True)
        else:
            self.esperando = 'displacement'
            self.explore_pub.publish(Empty())
            self.t = self.ahora()

    def pesos(self, msg):
        m = self.model
        z, ang = m.get_valid_beams(msg, step=4)
        xz = self.x[:, None] + z * np.cos(self.th[:, None] + ang)
        yz = self.y[:, None] + z * np.sin(self.th[:, None] + ang)
        f, c = m.world_to_grid(xz, yz)
        dentro = (f >= 0) & (f < m.height) & (c >= 0) & (c < m.width)
        logp = np.full(f.shape, m.out_of_bounds_log_prob)
        logp[dentro] = m.log_likelihood_field[f[dentro], c[dentro]]
        logw = ESCALA * logp.sum(axis=1)

        f, c = m.world_to_grid(self.x, self.y)
        f, c = np.clip(f, 0, m.height - 1), np.clip(c, 0, m.width - 1)
        logw[m.map_img[f, c] != 255] = -np.inf

        w = np.exp(logw - np.max(logw))
        return w / w.sum()

    def remuestrear(self, w):
        pos = (np.random.rand() + np.arange(N)) / N
        idx = np.minimum(np.searchsorted(np.cumsum(w), pos), N - 1)
        self.x, self.y, self.th = self.x[idx], self.y[idx], self.th[idx]

    def estimar(self):
        x, y = self.x.mean(), self.y.mean()
        s, c = np.sin(self.th).mean(), np.cos(self.th).mean()
        th = math.atan2(s, c)
        sth = math.sqrt(-2 * math.log(max(math.hypot(s, c), 1e-9)))
        return x, y, th, self.x.std(), self.y.std(), sth

    def publicar(self):
        msg = PoseArray()
        msg.header.frame_id = 'world_map'
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y, th in zip(self.x, self.y, self.th):
            p = Pose()
            p.position.x, p.position.y = float(x), float(y)
            q = quaternion_from_euler(0.0, 0.0, float(th))
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = q
            msg.poses.append(p)
        self.particles_pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(ParticleFilter())