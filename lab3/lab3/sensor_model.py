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
    def __init__(self, map_yaml_path: str, sigma_hit: float = 0.08):
        self.sigma_hit = sigma_hit

        # 1. Leer metadata del mapa (.yaml)
        with open(map_yaml_path, 'r') as f:
            map_meta = yaml.safe_load(f)

        self.resolution = float(map_meta['resolution'])
        self.origin_x = float(map_meta['origin'][0])
        self.origin_y = float(map_meta['origin'][1])

        # Resolver ruta de mapa.pgm relativa al yaml
        pgm_path = map_meta['image']
        if not os.path.isabs(pgm_path):
            pgm_path = os.path.join(os.path.dirname(map_yaml_path), pgm_path)

        # 2. Leer imagen del mapa (.pgm)
        self.map_img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
        if self.map_img is None:
            raise FileNotFoundError(f"No se pudo cargar el mapa: {pgm_path}")

        self.height, self.width = self.map_img.shape

        # 3. Precalcular el campo de verosimilitud (Likelihood Field)
        # En mapa.pgm: 0 = ocupado, 255 = libre.
        # distance_transform_edt calcula distancia desde celdas != 0 hacia celdas == 0
        free_mask = (self.map_img > 127).astype(np.uint8)
        dist_pixels = distance_transform_edt(free_mask)
        dist_meters = dist_pixels * self.resolution

        # Distribución Gaussiana de media 0 y desviación sigma_hit (solo P_hit)
        norm_factor = 1.0 / np.sqrt(2.0 * np.pi * (self.sigma_hit ** 2))
        self.likelihood_field = norm_factor * np.exp(
            -0.5 * (dist_meters ** 2) / (self.sigma_hit ** 2)
        )
        # Piso mínimo para evitar log(0)
        self.min_prob = 1e-9
        self.log_likelihood_field = np.log(np.maximum(self.likelihood_field, self.min_prob))
        self.out_of_bounds_log_prob = np.log(self.min_prob)

    def world_to_grid(self, x, y):
        """Convierte coordenadas métricas (origen abajo-izq) a índices (row, col)."""
        col = np.floor((x - self.origin_x) / self.resolution).astype(int)
        row = (self.height - 1) - np.floor((y - self.origin_y) / self.resolution).astype(int)
        return row, col

    def get_valid_beams(self, scan_msg: LaserScan, step: int = 4):
        """Filtra lecturas válidas (< z_max, finitas) y submuestrea para mayor velocidad."""
        ranges = np.array(scan_msg.ranges, dtype=np.float32)
        angles = scan_msg.angle_min + np.arange(len(ranges)) * scan_msg.angle_increment

        z_max = min(scan_msg.range_max, 3.99)  # Descartar lecturas en z_max = 4.0 m
        valid = np.isfinite(ranges) & (ranges > scan_msg.range_min) & (ranges < z_max)

        return ranges[valid][::step], angles[valid][::step]

    def compute_log_likelihood_single(self, x: float, y: float, theta: float, ranges: np.ndarray, angles: np.ndarray) -> float:
        """Evalúa una sola pose (útil para el Filtro de Partículas en Actividad 3)."""
        if len(ranges) == 0:
            return 0.0

        x_hit = x + ranges * np.cos(theta + angles)
        y_hit = y + ranges * np.sin(theta + angles)
        rows, cols = self.world_to_grid(x_hit, y_hit)

        in_bounds = (rows >= 0) & (rows < self.height) & (cols >= 0) & (cols < self.width)
        log_probs = np.full(len(ranges), self.out_of_bounds_log_prob, dtype=np.float64)
        log_probs[in_bounds] = self.log_likelihood_field[rows[in_bounds], cols[in_bounds]]

        return float(np.sum(log_probs))

    def compute_likelihood_grid(self, scan_msg: LaserScan, theta: float = 0.0, grid_step: int = 4, beam_step: int = 6):
        """
        Evalúa P(z_t | x_t, m) de forma vectorizada sobre toda la grilla del mapa
        para un ángulo fijo (theta = 0° en la demostración de Actividad 2).
        """
        ranges, angles = self.get_valid_beams(scan_msg, step=beam_step)
        if len(ranges) == 0:
            return np.zeros((self.height, self.width), dtype=np.float32)

        # Desplazamientos relativos de los rayos para theta fijo
        dx = ranges * np.cos(theta + angles)  # shape (K,)
        dy = ranges * np.sin(theta + angles)  # shape (K,)

        # Muestrear celdas libres del mapa cada grid_step píxeles
        rows_sample = np.arange(0, self.height, grid_step)
        cols_sample = np.arange(0, self.width, grid_step)
        grid_r, grid_c = np.meshgrid(rows_sample, cols_sample, indexing='ij')

        # Convertir celdas muestreadas a metros
        xs = self.origin_x + (grid_c + 0.5) * self.resolution
        ys = self.origin_y + (self.height - 1 - grid_r + 0.5) * self.resolution

        # Proyectar todos los rayos desde todas las poses simultáneamente
        # Shapes: (H_s, W_s, 1) + (1, 1, K) -> (H_s, W_s, K)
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

        # Convertir de log-likelihood a probabilidad normalizada [0, 1] sin underflow
        max_log = np.max(total_log_p[free_sub])
        prob_sub = np.exp(total_log_p - max_log)
        prob_sub[~free_sub] = 0.0

        # Reescalar al tamaño original del mapa para graficar encima
        prob_full = cv2.resize(prob_sub.astype(np.float32), (self.width, self.height), interpolation=cv2.INTER_NEAREST)
        return prob_full


class SensorModelDemoNode(Node):
    def __init__(self):
        super().__init__('sensor_model_node')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('sigma_hit', 0.08)

        map_yaml = self.get_parameter('map_yaml').get_parameter_value().string_value
        sigma_hit = self.get_parameter('sigma_hit').get_parameter_value().double_value

        self.model = LikelihoodFieldModel(map_yaml, sigma_hit=sigma_hit)
        self.latest_scan = None

        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.get_logger().info(f'Modelo de sensor listo. Mapa cargado desde: {map_yaml}')

        # Configurar visualización interactiva con Matplotlib
        # Configurar visualización en una sola figura
        plt.ion()
        self.fig, (self.ax_field, self.ax_prob) = plt.subplots(1, 2, figsize=(11, 5))

        self.ax_field.set_title('Campo de Verosimilitud')
        self.ax_field.imshow(self.model.likelihood_field, cmap='gray')

        self.ax_prob.set_title('P(z_t | x_t, m)')
        self.ax_prob.imshow(self.model.map_img, cmap='gray')
        self.heatmap = self.ax_prob.imshow(
            np.zeros_like(self.model.map_img, dtype=np.float32),
            cmap='hot', alpha=0.65, vmin=0.0, vmax=1.0
        )

        # Timer para refrescar el gráfico cada 0.5 s
        self.create_timer(0.5, self.update_plot)

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def update_plot(self):
        if self.latest_scan is None:
            return
        prob_map = self.model.compute_likelihood_grid(self.latest_scan, theta=0.0, grid_step=4, beam_step=6)
        self.heatmap.set_data(prob_map)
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