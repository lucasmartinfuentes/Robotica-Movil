#!/usr/bin/env python3
import os
import math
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
    def __init__(self, map_yaml_path, sigma_hit=0.15):
        self.sigma_hit = sigma_hit

        # Leer mapa
        with open(map_yaml_path, 'r') as f:
            map_meta = yaml.safe_load(f)

        self.resolution = float(map_meta['resolution'])
        self.origin_x = float(map_meta['origin'][0])
        self.origin_y = float(map_meta['origin'][1])

        pgm_path = map_meta['image']
        if not os.path.isabs(pgm_path):
            pgm_path = os.path.join(os.path.dirname(map_yaml_path), pgm_path)

        # Leer imagen del mapa en escala de grises 
        self.map_img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
        if self.map_img is None:
            raise FileNotFoundError(f"No se pudo cargar el mapa: {pgm_path}")

        self.height, self.width = self.map_img.shape

        # Precalcular el campo de verosimilitud 
        free_mask = (self.map_img > 127).astype(np.uint8)
        dist_pixels = distance_transform_edt(free_mask)
        dist_meters = dist_pixels * self.resolution

        # Aplicar fórmula de la Gaussiana de media 0 y desviación sigma_hit
        norm_factor = 1.0 / math.sqrt(2.0 * math.pi * (self.sigma_hit ** 2))
        self.likelihood_field = norm_factor * np.exp(
            -0.5 * (dist_meters ** 2) / (self.sigma_hit ** 2)
        )

        # Guardamos el logaritmo para sumar en vez de multiplicar
        self.min_prob = 1e-9
        self.log_likelihood_field = np.log(np.maximum(self.likelihood_field, self.min_prob))
        self.out_of_bounds_log_prob = math.log(self.min_prob)

    def world_to_grid(self, x, y):
        """Convierte coordenadas en metros (x, y) a índices de la imagen (fila, columna)"""
        col = math.floor((x - self.origin_x) / self.resolution)
        row = (self.height - 1) - math.floor((y - self.origin_y) / self.resolution)
        return row, col

    def get_valid_beams(self, scan_msg, num_beams=10):
        """Filtra los rayos válidos del LiDAR y devuelve como máximo num_beams rayos"""
        z_max = min(scan_msg.range_max, 3.99)
        valid_ranges = []
        valid_angles = []

        # Recorremos todas las lecturas del láser una por una
        for i, dist in enumerate(scan_msg.ranges):
            if not math.isfinite(dist):
                continue
            if scan_msg.range_min < dist < z_max:
                angle = scan_msg.angle_min + i * scan_msg.angle_increment
                valid_ranges.append(dist)
                valid_angles.append(angle)

        # Si hay más rayos que num_beams, tomamos una muestra equiespaciada
        total = len(valid_ranges)
        if total <= num_beams:
            return valid_ranges, valid_angles

        step = total / num_beams
        selected_ranges = []
        selected_angles = []
        for k in range(num_beams):
            idx = int(k * step)
            selected_ranges.append(valid_ranges[idx])
            selected_angles.append(valid_angles[idx])

        return selected_ranges, selected_angles

    def compute_log_likelihood_single(self, x, y, theta, ranges, angles):
        """Calcula la log-verosimilitud de una sola pose (x, y, theta)."""
        if len(ranges) == 0:
            return 0.0

        total_log_prob = 0.0

        for i in range(len(ranges)):
            dist = ranges[i]
            ang = angles[i]

            # Proyectar la punta del rayo al mapa
            x_hit = x + dist * math.cos(theta + ang)
            y_hit = y + dist * math.sin(theta + ang)

            row, col = self.world_to_grid(x_hit, y_hit)

            # Consultar el campo precalculado si cae dentro del mapa
            if 0 <= row < self.height and 0 <= col < self.width:
                total_log_prob += float(self.log_likelihood_field[row, col])
            else:
                total_log_prob += self.out_of_bounds_log_prob

        return total_log_prob

    def compute_likelihood_grid(self, scan_msg, theta=0.0, grid_step=10, num_beams=10):
        """Recorre el mapa cada grid_step píxeles y calcula P(z_t | x_t, m) para cada pose."""
        ranges, angles = self.get_valid_beams(scan_msg, num_beams=num_beams)
        if len(ranges) == 0:
            return np.zeros((self.height, self.width), dtype=np.float32)

        rows_list = list(range(0, self.height, grid_step))
        cols_list = list(range(0, self.width, grid_step))

        # Matriz para guardar el log-likelihood de cada pose evaluada
        log_grid = np.zeros((len(rows_list), len(cols_list)), dtype=np.float64)

        for i, r in enumerate(rows_list):
            for j, c in enumerate(cols_list):
                # Pasar de pixel (r, c) a metros (x, y)
                x = self.origin_x + (c + 0.5) * self.resolution
                y = self.origin_y + (self.height - 1 - r + 0.5) * self.resolution

                log_grid[i, j] = self.compute_log_likelihood_single(x, y, theta, ranges, angles)

        # Normalizar de log-likelihood a probabilidad en [0, 1]
        max_log = np.max(log_grid)
        prob_small = np.exp(log_grid - max_log).astype(np.float32)

        # Agrandar la matriz pequeña al tamaño original del mapa (suavizando los bordes)
        prob_full = cv2.resize(prob_small, (self.width, self.height), interpolation=cv2.INTER_LINEAR)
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

        # Graficar
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(6, 6))
        self.ax.set_title('P[zt | xt, m]')
        self.ax.axis('off')

        self.img_plot = self.ax.imshow(
            np.zeros((self.model.height, self.model.width), dtype=np.float32),
            cmap='gray', vmin=0.0, vmax=1.0
        )

        self.create_timer(0.5, self.update_plot)

    def scan_callback(self, msg):
        self.latest_scan = msg

    def update_plot(self):
        if self.latest_scan is None:
            return

        prob_map = self.model.compute_likelihood_grid(self.latest_scan, theta=0.0, grid_step=10)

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