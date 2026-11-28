#!/usr/bin/env python3
import os
import yaml
import cv2
import numpy as np
from scipy.ndimage import distance_transform_edt
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class LikelihoodFieldModel:
    def __init__(self, map_yaml_path: str, sigma_hit: float = 0.15):
        self.sigma_hit = sigma_hit

        # leer mapa
        with open(map_yaml_path, 'r') as f:
            map_meta = yaml.safe_load(f)

        self.resolution = float(map_meta['resolution'])
        self.origin_x = float(map_meta['origin'][0])
        self.origin_y = float(map_meta['origin'][1])

        pgm_path = map_meta['image']
        if not os.path.isabs(pgm_path):
            pgm_path = os.path.join(os.path.dirname(map_yaml_path), pgm_path)

        # Leer imagen del mapa 
        self.map_img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
        if self.map_img is None:
            raise FileNotFoundError(f"No se pudo cargar el mapa: {pgm_path}")

        self.height, self.width = self.map_img.shape

        # Precalcular el campo de verosimilitud 
        # distance_transform_edt calcula distancia desde celdas != 0 hacia celdas == 0
        free_mask = (self.map_img > 127).astype(np.uint8)
        dist_pixels = distance_transform_edt(free_mask)
        dist_meters = dist_pixels * self.resolution

        # Distribución Gaussiana de media 0 y desviación sigma_hit 
        norm_factor = 1.0 / np.sqrt(2.0 * np.pi * (self.sigma_hit ** 2))
        self.likelihood_field = norm_factor * np.exp(
            -0.5 * (dist_meters ** 2) / (self.sigma_hit ** 2)
        )
        # Piso mínimo para evitar log(0)
        self.min_prob = 1e-9
        self.log_likelihood_field = np.log(np.maximum(self.likelihood_field, self.min_prob))
        self.out_of_bounds_log_prob = np.log(self.min_prob)

    def world_to_grid(self, x, y):
        """Convierte coordenadas métricas a índices"""
        col = np.floor((x - self.origin_x) / self.resolution).astype(int)
        row = (self.height - 1) - np.floor((y - self.origin_y) / self.resolution).astype(int)
        return row, col

    def get_valid_beams(self, scan_msg: LaserScan, num_beams: int = 10):
        ranges = np.array(scan_msg.ranges, dtype=np.float32)
        angles = scan_msg.angle_min + np.arange(len(ranges)) * scan_msg.angle_increment

        z_max = min(scan_msg.range_max, 3.99)
        valid = np.isfinite(ranges) & (ranges > scan_msg.range_min) & (ranges < z_max)

        valid_ranges = ranges[valid]
        valid_angles = angles[valid]

        if len(valid_ranges) > num_beams:
            idx = np.linspace(0, len(valid_ranges) - 1, num_beams, dtype=int)
            return valid_ranges[idx], valid_angles[idx]
        return valid_ranges, valid_angles

    def compute_log_likelihood_single(self, x: float, y: float, theta: float, ranges: np.ndarray, angles: np.ndarray) -> float:
        """Evalúa una sola pose"""
        if len(ranges) == 0:
            return 0.0

        x_hit = x + ranges * np.cos(theta + angles)
        y_hit = y + ranges * np.sin(theta + angles)
        rows, cols = self.world_to_grid(x_hit, y_hit)

        in_bounds = (rows >= 0) & (rows < self.height) & (cols >= 0) & (cols < self.width)
        log_probs = np.full(len(ranges), self.out_of_bounds_log_prob, dtype=np.float64)
        log_probs[in_bounds] = self.log_likelihood_field[rows[in_bounds], cols[in_bounds]]

        return float(np.sum(log_probs))

    def compute_likelihood_grid(self, scan_msg: LaserScan, theta: float = 0.0, grid_step: int = 4, num_beams: int = 10):
        """
        Evalúa P(z_t | x_t, m) de forma vectorizada sobre toda la grilla del mapa
        para un ángulo fijo (theta = 0° por enunciado)
        """
        ranges, angles = self.get_valid_beams(scan_msg, num_beams=num_beams)
        if len(ranges) == 0:
            return np.zeros((self.height, self.width), dtype=np.float32)

        # Desplazamientos relativos de los rayos para theta fijo
        dx = ranges * np.cos(theta + angles) 
        dy = ranges * np.sin(theta + angles)  

        # Muestrear celdas libres del mapa cada grid_step píxeles
        rows_sample = np.arange(0, self.height, grid_step)
        cols_sample = np.arange(0, self.width, grid_step)
        grid_r, grid_c = np.meshgrid(rows_sample, cols_sample, indexing='ij')

        # Convertir celdas muestreadas a metros
        xs = self.origin_x + (grid_c + 0.5) * self.resolution
        ys = self.origin_y + (self.height - 1 - grid_r + 0.5) * self.resolution

        # Proyectar todos los rayos desde todas las poses simultáneamente
        x_hits = xs[:, :, None] + dx[None, None, :]
        y_hits = ys[:, :, None] + dy[None, None, :]

        hit_r, hit_c = self.world_to_grid(x_hits, y_hits)
        in_bounds = (hit_r >= 0) & (hit_r < self.height) & (hit_c >= 0) & (hit_c < self.width)

        log_p = np.full(hit_r.shape, self.out_of_bounds_log_prob, dtype=np.float64)
        log_p[in_bounds] = self.log_likelihood_field[hit_r[in_bounds], hit_c[in_bounds]]

        # Sumar log-probabilidades a lo largo de los K rayos
        total_log_p = np.sum(log_p, axis=2)

        # Enmascarar obstáculos (el robot no puede estar dentro de una pared)
        free_sub = self.map_img[grid_r, grid_c] > 127
        if not np.any(free_sub):
            return np.zeros((self.height, self.width), dtype=np.float32)

        # Convertir de log-likelihood a probabilidad normalizada
        max_log = np.max(total_log_p)
        prob_sub = np.exp(total_log_p - max_log)

        # Interpolación lineal para que el barrido de 10 pixeles se vea suave
        prob_full = cv2.resize(
            prob_sub.astype(np.float32),
            (self.width, self.height),
            interpolation=cv2.INTER_LINEAR
        )
        return prob_full


class SensorModelDemoNode(Node):
    def __init__(self):
        super().__init__('sensor_model_node')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('sigma_hit', 0.15)

        map_yaml = self.get_parameter('map_yaml').get_parameter_value().string_value
        sigma_hit = self.get_parameter('sigma_hit').get_parameter_value().double_value

        self.model = LikelihoodFieldModel(map_yaml, sigma_hit=sigma_hit)
        self.latest_scan = None

        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.get_logger().info(f'Modelo de sensor listo. Mapa cargado desde: {map_yaml}')

        # Plot
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(6, 6))
        self.ax.set_title('P[zt | xt, m]')
        self.ax.axis('off')

        self.img_plot = self.ax.imshow(
            np.zeros_like(self.model.map_img, dtype=np.float32),
            cmap='gray', vmin=0.0, vmax=1.0
        )

        self.create_timer(0.5, self.update_plot)

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def update_plot(self):
        if self.latest_scan is None:
            return
        prob_map = self.model.compute_likelihood_grid(self.latest_scan, theta=0.0, grid_step=10)

        # Fondo gris base + verosimilitud en blanco, y paredes en negro puro (0.0)
        display = 0.4 + 0.6 * prob_map
        display[self.model.map_img < 127] = 0.0

        self.img_plot.set_data(display)
        self.fig.canvas.draw_idle()
        self.fig.canvas.flush_events()


def main(args=None):
    rclpy.init(args=args)
    node = SensorModelDemoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()