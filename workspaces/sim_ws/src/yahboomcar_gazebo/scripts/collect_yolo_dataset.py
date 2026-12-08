#!/usr/bin/env python3
import os
import math
import time
import random
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from gazebo_msgs.srv import SetEntityState
from gazebo_msgs.msg import EntityState
from cv_bridge import CvBridge

# Классы YOLO и их 3D-координаты центра + габариты (w, h) в мире smart_city.world
OBJECTS_3D = [
    # (class_id, class_name, x, y, z_center, width_m, height_m)
    (0, "stop",            -0.15, -1.42, 0.11, 0.06, 0.06),
    (1, "speed_60",         1.92, -0.80, 0.11, 0.06, 0.06),
    (2, "speed_40",         1.92,  0.00, 0.11, 0.06, 0.06),
    (3, "speed_20",         1.92,  0.70, 0.11, 0.06, 0.06),
    (4, "pedestrian_sign", -0.25, -0.68, 0.11, 0.06, 0.06),
    (4, "pedestrian_sign",  0.68, -0.32, 0.11, 0.06, 0.06),
    (5, "brick_sign",       0.68,  0.35, 0.11, 0.06, 0.06),
    (6, "traffic_light",   -0.18, -0.68, 0.21, 0.06, 0.14),
    (7, "pedestrian",       0.95, -0.26, 0.07, 0.05, 0.14),
]

CLASS_NAMES = ["stop", "speed_60", "speed_40", "speed_20", "pedestrian_sign", "brick_sign", "traffic_light", "pedestrian"]

class YoloDatasetCollector(Node):
    def __init__(self, out_dir="/ros2_ws/yolo_dataset", num_samples=200):
        super().__init__('yolo_dataset_collector')
        self.out_dir = out_dir
        self.num_samples = num_samples
        self.bridge = CvBridge()
        self.latest_img = None
        self.cam_info = None

        os.makedirs(f"{out_dir}/images/train", exist_ok=True)
        os.makedirs(f"{out_dir}/labels/train", exist_ok=True)

        # Создаем data.yaml для YOLOv8/v11
        with open(f"{out_dir}/data.yaml", "w") as f:
            f.write(f"path: {out_dir}\ntrain: images/train\nval: images/train\n\nnc: {len(CLASS_NAMES)}\nnames: {CLASS_NAMES}\n")

        self.create_subscription(Image, '/image_raw', self.img_cb, 10)
        self.create_subscription(CameraInfo, '/camera_info', self.info_cb, 10)
        self.set_state_cli = self.create_client(SetEntityState, '/set_entity_state')

    def img_cb(self, msg):
        self.latest_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def info_cb(self, msg):
        self.cam_info = msg

    def teleport_robot(self, x, y, yaw):
        req = SetEntityState.Request()
        req.state = EntityState()
        req.state.name = 'yahboomcar'
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = 0.04
        req.state.pose.orientation.z = math.sin(yaw / 2.0)
        req.state.pose.orientation.w = math.cos(yaw / 2.0)
        future = self.set_state_cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)

    def project_objects(self, rx, ry, ryaw):
        # Смещение камеры относительно base_footprint (~0.10м вперед, 0.13м вверх)
        cx_w = rx + 0.10 * math.cos(ryaw)
        cy_w = ry + 0.10 * math.sin(ryaw)
        cz_w = 0.13

        fx = self.cam_info.k[0]
        fy = self.cam_info.k[4]
        cx = self.cam_info.k[2]
        cy = self.cam_info.k[5]
        W, H = self.cam_info.width, self.cam_info.height

        labels = []
        for cls_id, _, ox, oy, oz, ow, oh in OBJECTS_3D:
            dx = ox - cx_w
            dy = oy - cy_w
            dz = oz - cz_w

            # Перевод в систему координат камеры (X_forward, Y_left, Z_up)
            x_fwd = dx * math.cos(ryaw) + dy * math.sin(ryaw)
            y_left = -dx * math.sin(ryaw) + dy * math.cos(ryaw)

            # Фильтруем объекты сзади или слишком далеко (> 2.2 м)
            if x_fwd < 0.20 or x_fwd > 2.20:
                continue

            u = cx - fx * (y_left / x_fwd)
            v = cy - fy * (dz / x_fwd)

            bw = (fx * ow) / x_fwd
            bh = (fy * oh) / x_fwd

            if 0 <= u < W and 0 <= v < H:
                x_norm = max(0.0, min(1.0, u / W))
                y_norm = max(0.0, min(1.0, v / H))
                w_norm = max(0.01, min(1.0, bw / W))
                h_norm = max(0.01, min(1.0, bh / H))
                labels.append(f"{cls_id} {x_norm:.6f} {y_norm:.6f} {w_norm:.6f} {h_norm:.6f}")
        return labels

    def run(self):
        while self.cam_info is None or self.latest_img is None:
            rclpy.spin_once(self, timeout_sec=0.1)

        # Коридоры дорог, по которым расставляем робота
        road_zones = [
            (-1.5, 0.5, -1.25, -0.85),  # Нижняя прямая
            (0.4, 1.8, -1.25, 0.80),    # Правая прямая
            (-1.5, 0.5, 0.05, 0.45),    # Верхняя левая прямая
        ]

        saved = 0
        attempts = 0
        while saved < self.num_samples and attempts < self.num_samples * 5:
            attempts += 1
            xmin, xmax, ymin, ymax = random.choice(road_zones)
            rx = random.uniform(xmin, xmax)
            ry = random.uniform(ymin, ymax)
            ryaw = random.uniform(-math.pi, math.pi)

            self.teleport_robot(rx, ry, ryaw)
            time.sleep(0.15)
            for _ in range(3):
                rclpy.spin_once(self, timeout_sec=0.05)

            labels = self.project_objects(rx, ry, ryaw)
            if len(labels) > 0:
                fname = f"frame_{saved:04d}"
                cv2.imwrite(f"{self.out_dir}/images/train/{fname}.jpg", self.latest_img)
                with open(f"{self.out_dir}/labels/train/{fname}.txt", "w") as f:
                    f.write("\n".join(labels) + "\n")
                saved += 1
                if saved % 20 == 0:
                    print(f"Собрано и размечено {saved}/{self.num_samples} кадров...")

        print(f"\nГотово! Датасет сохранен в {self.out_dir} ({saved} кадров).")

def main():
    rclpy.init()
    node = YoloDatasetCollector(num_samples=200)
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
