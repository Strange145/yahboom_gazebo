"""Карта для ЛР4 и ЛР5: чтение PGM/YAML и поле расстояний до препятствий.

    from yahboomcar_tools.grid_map import GridMap
    grid = GridMap.from_msg(msg)          # msg - nav_msgs/OccupancyGrid из /map
    d = grid.distance(x, y)               # x, y - массивы numpy любой формы, м
    poses = grid.sample_free(n, rng)      # n случайных поз (x, y, yaw) на свободных клетках
"""
import math

import numpy as np


def _distance_transform(free_mask):
    """Расстояние (в клетках) от каждой клетки до ближайшей занятой."""
    try:
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter('ignore')  # SciPy из apt ругается на версию NumPy
            from scipy.ndimage import distance_transform_edt
        return distance_transform_edt(free_mask)
    except ImportError:
        import cv2
        src = np.where(free_mask, 255, 0).astype(np.uint8)
        return cv2.distanceTransform(src, cv2.DIST_L2, 5).astype(np.float64)


class GridMap:
    """Карта занятости и поле расстояний до ближайшего препятствия."""

    def __init__(self, data, width, height, resolution, origin_x, origin_y,
                 origin_yaw=0.0, max_dist=2.0):
        grid = np.asarray(data, dtype=np.int16).reshape(height, width)
        # Поля вокруг карты: луч, попавший чуть дальше крайней стены, тоже получает малое расстояние
        pad = int(math.ceil(0.5 / resolution))
        grid = np.pad(grid, pad, constant_values=-1)
        height, width = grid.shape
        c, s = math.cos(origin_yaw), math.sin(origin_yaw)
        shift = pad * resolution
        origin_x, origin_y = origin_x - (c - s) * shift, origin_y - (s + c) * shift
        self.width = width
        self.height = height
        self.resolution = resolution
        self.origin = (origin_x, origin_y, origin_yaw)
        self.max_dist = max_dist
        self.occupied = grid >= 65
        self.free = (grid >= 0) & (grid <= 25)

        if self.occupied.any():
            dist = _distance_transform(~self.occupied) * resolution
        else:
            dist = np.full(grid.shape, max_dist)
        # dist[row, col]: расстояние в метрах до ближайшего препятствия
        self.dist = np.minimum(dist, max_dist)
        self._free_cells = np.argwhere(self.free)

    def world_to_cell(self, x, y):
        ox, oy, oyaw = self.origin
        dx, dy = x - ox, y - oy
        if oyaw != 0.0:
            c, s = math.cos(-oyaw), math.sin(-oyaw)
            dx, dy = c * dx - s * dy, s * dx + c * dy
        col = np.floor(dx / self.resolution).astype(np.int64)
        row = np.floor(dy / self.resolution).astype(np.int64)
        return row, col

    def distance(self, x, y):
        """Расстояние до ближайшего препятствия для массивов координат."""
        row, col = self.world_to_cell(x, y)
        inside = (row >= 0) & (row < self.height) & (col >= 0) & (col < self.width)
        out = np.full(np.shape(x), self.max_dist)
        out[inside] = self.dist[row[inside], col[inside]]
        return out

    @classmethod
    def from_msg(cls, msg, max_dist=2.0):
        """Карта из сообщения nav_msgs/OccupancyGrid (топик /map)."""
        info, q = msg.info, msg.info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return cls(msg.data, info.width, info.height, info.resolution,
                   info.origin.position.x, info.origin.position.y, yaw, max_dist)

    def sample_free(self, n, rng):
        """n случайных поз в свободных клетках карты."""
        if len(self._free_cells) == 0:
            raise ValueError('На карте нет свободных клеток')
        idx = rng.integers(0, len(self._free_cells), n)
        rows, cols = self._free_cells[idx, 0], self._free_cells[idx, 1]
        lx = (cols + rng.random(n)) * self.resolution
        ly = (rows + rng.random(n)) * self.resolution
        ox, oy, oyaw = self.origin
        c, s = math.cos(oyaw), math.sin(oyaw)
        x = ox + c * lx - s * ly
        y = oy + s * lx + c * ly
        yaw = rng.uniform(-np.pi, np.pi, n)
        return np.column_stack([x, y, yaw])


def load_map_yaml(path):
    """Чтение карты map_saver (YAML + PGM) в формат OccupancyGrid.

    Возвращает (data, width, height, resolution, origin_x, origin_y, origin_yaw),
    где data - список значений -1 / 0 / 100 построчно снизу вверх, как в /map.
    Правила те же, что у nav2_map_server в режиме trinary.
    """
    import os
    import yaml
    from PIL import Image

    with open(path) as f:
        meta = yaml.safe_load(f)
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(path)), image)
    img = np.asarray(Image.open(image).convert('L'), dtype=np.float64)

    occ = img / 255.0 if meta.get('negate', 0) else (255.0 - img) / 255.0
    grid = np.full(img.shape, -1, dtype=np.int8)
    grid[occ > meta.get('occupied_thresh', 0.65)] = 100
    grid[occ < meta.get('free_thresh', 0.25)] = 0
    grid = grid[::-1]  # в PGM первая строка - верх карты, в OccupancyGrid - низ

    origin = meta.get('origin', [0.0, 0.0, 0.0])
    return (grid.ravel().tolist(), img.shape[1], img.shape[0], float(meta['resolution']),
            float(origin[0]), float(origin[1]), float(origin[2]))
