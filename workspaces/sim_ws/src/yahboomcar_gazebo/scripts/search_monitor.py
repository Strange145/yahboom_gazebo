#!/usr/bin/env python3
"""ЛР5: независимая оценка движения по маршруту и карты объектов студента.

Подписки:   /route/path (Path, QoS transient local), /route/state (String), /cmd_vel, TF map -> base_footprint,
            /objects/map (String, JSON: [{"label": "stop", "x": 1.0, "y": 0.5, "hits": 12}, ...]),
            /model_states (истинные координаты, только симулятор)
Публикации: /objects/markers (MarkerArray для RViz2)
Журналы:    route.csv, route_plan.csv, objects.csv в out_dir, рисунок строит plot_lr5.py
"""
import csv
import json
import math
import os

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Path
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# Класс -> (начало имени модели в мире, цвет маркера)
CLASSES = {'stop': ('sign_stop', (0.9, 0.1, 0.1)), 'speed_limit': ('sign_speed', (0.1, 0.3, 0.9)),
           'pedestrian_crossing': ('sign_pedestrian', (0.0, 0.7, 0.9)), 'road_works': ('sign_brick', (1.0, 0.5, 0.0)),
           'traffic_light': ('traffic_light', (1.0, 0.9, 0.0)), 'pedestrian': ('ped_', (0.8, 0.0, 0.8))}


def segment_distance(p, a, b):
    """Расстояние от точки p до отрезка ab."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    k = 0.0 if n == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n))
    return math.hypot(p[0] - a[0] - k * dx, p[1] - a[1] - k * dy)


class SearchMonitor(Node):
    def __init__(self):
        super().__init__('search_monitor')
        self.dir = self.declare_parameter('out_dir', '/ros2_ws/sim_ws/lr5_results').value
        truth = self.declare_parameter('use_ground_truth', True).value
        os.makedirs(self.dir, exist_ok=True)
        for name in ('route_plan.csv', 'objects.csv'):         # журналы прошлого запуска
            if os.path.exists(os.path.join(self.dir, name)):
                os.remove(os.path.join(self.dir, name))
        self.file = open(os.path.join(self.dir, 'route.csv'), 'w', newline='', buffering=1)
        self.csv = csv.writer(self.file, lineterminator='\n')
        self.csv.writerow(['t', 'x', 'y', 'yaw', 'cross_track', 'v', 'w', 'state'])
        self.route, self.state, self.cmd, self.truth = [], '', Twist(), {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/objects/markers', 10)
        self.create_subscription(Path, '/route/path', self.on_path, latched)
        self.create_subscription(String, '/route/state', lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: setattr(self, 'cmd', m), 10)
        self.create_subscription(String, '/objects/map', self.on_objects, 10)
        if truth:
            from gazebo_msgs.msg import ModelStates
            self.create_subscription(ModelStates, '/model_states', self.on_models, 10)
        self.create_timer(0.1, self.step)
        self.get_logger().info(f'Журналы: {self.dir}')

    def on_models(self, msg):
        self.truth = {n: (p.position.x, p.position.y) for n, p in zip(msg.name, msg.pose)}

    def on_path(self, msg):
        self.route = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        with open(os.path.join(self.dir, 'route_plan.csv'), 'w') as f:
            f.write('x,y\n' + ''.join(f'{x:.3f},{y:.3f}\n' for x, y in self.route))

    def step(self):
        if len(self.route) < 2 or not self.state:
            return
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time()).transform
        except Exception:
            self.get_logger().warn('Нет TF map -> base_footprint: фильтр частиц запущен?', throttle_duration_sec=5.0)
            return
        x, y, q = t.translation.x, t.translation.y, t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cross = min(segment_distance((x, y), a, b) for a, b in zip(self.route, self.route[1:]))
        self.csv.writerow([f'{self.get_clock().now().nanoseconds * 1e-9:.3f}', f'{x:.3f}', f'{y:.3f}', f'{yaw:.3f}',
                           f'{cross:.3f}', f'{self.cmd.linear.x:.3f}', f'{self.cmd.angular.z:.3f}', self.state])

    def on_objects(self, msg):
        try:
            objects = [(o['label'], float(o['x']), float(o['y']), int(o['hits'])) for o in json.loads(msg.data)]
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().error(f'/objects/map: неверный формат ({e!r})', throttle_duration_sec=5.0)
            return
        markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        rows = []
        for i, (label, x, y, hits) in enumerate(sorted(objects)):
            prefix, color = CLASSES.get(label, ('?', (1.0, 1.0, 1.0)))
            near = [(math.hypot(tx - x, ty - y), n, tx, ty) for n, (tx, ty) in self.truth.items() if n.startswith(prefix)]
            err, name, tx, ty = min(near) if near else (math.nan, '', math.nan, math.nan)
            rows.append([label, f'{x:.3f}', f'{y:.3f}', hits, name, f'{tx:.3f}', f'{ty:.3f}', f'{err:.3f}'])
            for kind in (Marker.CYLINDER, Marker.TEXT_VIEW_FACING):
                m = Marker(ns='objects', id=2 * i + (kind != Marker.CYLINDER), type=kind)
                m.header.frame_id = 'map'
                m.pose.position.x, m.pose.position.y, m.pose.orientation.w = x, y, 1.0
                m.color.r, m.color.g, m.color.b, m.color.a = (*color, 0.9)
                m.scale.x, m.scale.y, m.scale.z = 0.08, 0.08, 0.1
                m.pose.position.z = 0.05
                if kind != Marker.CYLINDER:
                    m.pose.position.z, m.text = 0.25, f'{label} ({hits})'
                markers.markers.append(m)
        self.pub.publish(markers)
        with open(os.path.join(self.dir, 'objects.csv'), 'w', newline='') as f:
            w = csv.writer(f, lineterminator='\n')
            w.writerow(['class', 'x', 'y', 'hits', 'true_model', 'true_x', 'true_y', 'error_m'])
            w.writerows(rows)


def main():
    rclpy.init()
    node = SearchMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.file.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
