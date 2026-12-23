#!/usr/bin/env python3
"""ЛР2: сбор кадров для датасета YOLO в симуляторе.

Робот переставляется в случайные точки дороги (сервис /set_entity_state), для каждой точки
сохраняются кадр камеры и описание сцены. Рамок здесь нет: их вычисляет скрипт студента.

  ros2 run yahboomcar_gazebo collect_frames.py --ros-args -p num_samples:=400

Результат: /ros2_ws/yolo_dataset/raw/frame_00000.jpg и frame_00000.json:
  width, height     размер кадра
  fx, fy, cx, cy    параметры камеры из /camera_info
  camera.R          матрица 3×3: столбцы - оси камеры (x вперёд, y влево, z вверх) в координатах мира
  camera.p          положение камеры в мире, м
  objects           name, label, center [x, y, z], width, height (м),
                    face_yaw - направление лицевой стороны в мире, рад (null - виден со всех сторон)
  buildings         name, center [x, y, z], size [по x, по y, по z] - здания, которые закрывают объекты
"""
import glob
import json
import math
import os
import random
import time

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import SetEntityState, GetEntityState
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener

# Модели мира smart_city.world: имя -> (класс, центр габарита по z, ширина, высота, угол лицевой стороны)
# Угол задан в системе модели: знаки смотрят вдоль +x, светофоры - вдоль -y, пешеход виден со всех сторон.
OBJECTS = {
    'sign_stop_1':      ('stop', 0.11, 0.06, 0.06, 0.0),
    'sign_speed_60':    ('speed_limit', 0.11, 0.06, 0.06, 0.0),
    'sign_speed_60_2':  ('speed_limit', 0.11, 0.06, 0.06, 0.0),
    'sign_speed_40':    ('speed_limit', 0.11, 0.06, 0.06, 0.0),
    'sign_speed_40_2':  ('speed_limit', 0.11, 0.06, 0.06, 0.0),
    'sign_speed_20':    ('speed_limit', 0.11, 0.06, 0.06, 0.0),
    'sign_pedestrian_1': ('pedestrian_crossing', 0.11, 0.06, 0.06, 0.0),
    'sign_pedestrian_2': ('pedestrian_crossing', 0.11, 0.06, 0.06, 0.0),
    'sign_pedestrian_3': ('pedestrian_crossing', 0.11, 0.06, 0.06, 0.0),
    'sign_brick_1':     ('road_works', 0.11, 0.06, 0.06, 0.0),
    'sign_brick_2':     ('road_works', 0.11, 0.06, 0.06, 0.0),
    'traffic_light_1':  ('traffic_light', 0.21, 0.06, 0.14, -math.pi / 2),
    'traffic_light_2':  ('traffic_light', 0.21, 0.06, 0.14, -math.pi / 2),
    'traffic_light_3':  ('traffic_light', 0.21, 0.06, 0.14, -math.pi / 2),
    'ped_1':            ('pedestrian', 0.07, 0.045, 0.14, None),
}

# Здания: имя -> размеры по осям x, y, z, м (стоят на земле, стороны параллельны осям мира)
BUILDINGS = {'b_top': (0.36, 0.26, 0.30), 'b_bot': (0.36, 0.20, 0.24)}

# Прямоугольники дорог (x_min, x_max, y_min, y_max), где можно ставить робота
# Пешеходные переходы на полотне дороги: x_min, x_max, y_min, y_max
CROSSWALKS = [(-0.16, 0.05, -1.36, -0.74), (-0.52, -0.31, -0.12, 0.46), (0.10, 0.65, -0.40, -0.19), (1.28, 1.83, -0.40, -0.19)]
ROAD_ZONES = [
    (-0.95, 1.20, -1.35, -0.78),   # нижняя прямая
    (1.27, 1.83, -0.70, 0.60),     # правая прямая
    (-0.95, 0.05, -0.12, 0.42),    # верхняя левая прямая
    (0.07, 0.63, -1.30, 0.60),     # дорога между островками
    (-1.80, -1.28, -0.85, -0.05),  # левый поворот
    (0.45, 1.45, 0.85, 1.25),      # арка
]


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class FrameCollector(Node):
    def __init__(self):
        super().__init__('frame_collector')
        self.declare_parameter('out_dir', '/ros2_ws/yolo_dataset/raw')
        self.declare_parameter('num_samples', 400)
        self.declare_parameter('robot_name', 'yahboomcar')
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('seed', 0)
        self.declare_parameter('clearance', 0.30)  # не ставить робота ближе этого к объектам, м
        gp = lambda n: self.get_parameter(n).value  # noqa: E731
        self.gp = gp
        random.seed(gp('seed'))

        self.out_dir = gp('out_dir')
        os.makedirs(self.out_dir, exist_ok=True)
        for f in glob.glob(f'{self.out_dir}/frame_*'):      # кадры прошлого сбора
            os.remove(f)

        self.latest = None          # (кадр, время получения)
        self.cam_info = None
        self.create_subscription(Image, '/image_raw', self.img_cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera_info', lambda m: setattr(self, 'cam_info', m),
                                 qos_profile_sensor_data)
        self.set_cli = self.create_client(SetEntityState, '/set_entity_state')
        self.get_cli = self.create_client(GetEntityState, '/get_entity_state')
        self.reset_cli = self.create_client(Empty, '/reset_world')
        # Позы объектов - из /model_states на каждый кадр: светофоры и пешеход не закреплены,
        # и если их задеть, они сдвигаются
        self.model_poses = {}
        self.create_subscription(ModelStates, '/model_states', self.models_cb, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def img_cb(self, msg):
        f = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        self.latest = (f[:, :, ::-1].copy() if msg.encoding == 'rgb8' else f.copy(), time.time())

    def models_cb(self, msg):
        self.model_poses = dict(zip(msg.name, msg.pose))

    def reset_world(self):
        """Вернуть все модели (и робота) в исходные позы."""
        if self.reset_cli.wait_for_service(timeout_sec=5.0):
            self.call(self.reset_cli, Empty.Request())
            time.sleep(1.0)

    def call(self, cli, req, timeout=5.0):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        return fut.result()

    def entity_pose(self, name):
        req = GetEntityState.Request()
        req.name = name
        res = self.call(self.get_cli, req)
        return res.state.pose if res and res.success else None

    def teleport(self, x, y, yaw):
        req = SetEntityState.Request()
        req.state.name = self.gp('robot_name')
        req.state.pose.position.x, req.state.pose.position.y, req.state.pose.position.z = x, y, 0.01
        req.state.pose.orientation.z, req.state.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        req.state.reference_frame = 'world'
        self.call(self.set_cli, req)

    def wait_fresh_frame(self, after, timeout=5.0):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.latest and self.latest[1] > after:
                return self.latest[0]
        return None

    def camera_pose(self):
        """Поза камеры в мире: поза робота из Gazebo ∘ base_footprint->camera из TF."""
        robot = self.entity_pose(self.gp('robot_name'))
        t = self.tf_buffer.lookup_transform('base_footprint', self.gp('camera_frame'), Time())
        R_r = quat_to_matrix(robot.orientation)
        p_r = np.array([robot.position.x, robot.position.y, robot.position.z])
        tr = t.transform
        R_c = quat_to_matrix(tr.rotation)
        p_c = np.array([tr.translation.x, tr.translation.y, tr.translation.z])
        return R_r @ R_c, p_r + R_r @ p_c

    def objects_info(self):
        """Описание объектов для разметки: где стоит, каких размеров, куда смотрит лицевой стороной."""
        out = []
        for name, (label, z, width, height, face) in OBJECTS.items():
            pose = self.model_poses.get(name)
            if pose is None:
                continue
            face_yaw = None if face is None else yaw_of(pose.orientation) + face
            out.append({'name': name, 'label': label, 'center': [pose.position.x, pose.position.y, z],
                        'width': width, 'height': height, 'face_yaw': face_yaw})
        return out

    @staticmethod
    def random_point():
        x0, x1, y0, y1 = random.choice(ROAD_ZONES)
        return random.uniform(x0, x1), random.uniform(y0, y1)

    @staticmethod
    def sees(pose, face, x, y):
        """Стоит ли точка (x, y) перед лицевой стороной объекта на расстоянии 0,35-1,6 м."""
        dx, dy = x - pose.position.x, y - pose.position.y
        if not 0.35 < math.hypot(dx, dy) < 1.6:
            return False
        return face is None or math.cos(math.atan2(dy, dx) - yaw_of(pose.orientation) - face) > 0.5

    def run(self):
        while rclpy.ok() and (self.cam_info is None or self.latest is None):
            rclpy.spin_once(self, timeout_sec=0.1)
        for cli in (self.set_cli, self.get_cli):
            cli.wait_for_service(timeout_sec=10.0)
        self.reset_world()
        while rclpy.ok() and not self.model_poses:
            rclpy.spin_once(self, timeout_sec=0.1)
        home = {n: self.model_poses[n] for n in OBJECTS if n in self.model_poses}
        targets = list(home)
        clearance = self.gp('clearance')
        self.get_logger().info(f'Объектов в мире: {len(targets)}, собираю {self.gp("num_samples")} кадров')

        saved = attempts = 0
        n = self.gp('num_samples')
        while rclpy.ok() and saved < n and attempts < n * 6:
            attempts += 1
            rx, ry = self.random_point()
            # Две трети кадров - перед случайным объектом (иначе редкие знаки почти не попадут в датасет),
            # остальные - случайное место и направление
            if random.random() < 0.67:
                name = random.choice(targets)
                for _ in range(200):
                    if self.sees(home[name], OBJECTS[name][4], rx, ry):
                        break
                    rx, ry = self.random_point()
                t = home[name].position
                ryaw = math.atan2(t.y - ry, t.x - rx) + random.uniform(-0.4, 0.4)
            else:
                ryaw = random.uniform(-math.pi, math.pi)
            if any(math.hypot(rx - q.position.x, ry - q.position.y) < clearance for q in home.values()):
                continue  # иначе робот собьёт знак или светофор
            t0 = time.time()
            self.teleport(rx, ry, ryaw)
            frame = self.wait_fresh_frame(t0 + 0.3)  # кадр, снятый уже после перестановки
            if frame is None:
                continue
            try:
                R, p = self.camera_pose()
            except Exception as e:
                self.get_logger().warn(f'Нет позы камеры: {e}', throttle_duration_sec=5.0)
                continue
            k = self.cam_info.k
            name = f'{self.out_dir}/frame_{saved:05d}'
            cv2.imwrite(f'{name}.jpg', frame)
            with open(f'{name}.json', 'w') as f:
                json.dump({'width': self.cam_info.width, 'height': self.cam_info.height,
                           'fx': k[0], 'fy': k[4], 'cx': k[2], 'cy': k[5],
                           'camera': {'R': R.tolist(), 'p': p.tolist()}, 'objects': self.objects_info(),
                           'crosswalks': [[[a, c], [b, c], [b, d], [a, d]] for a, b, c, d in CROSSWALKS],
                           'buildings': [{'name': n, 'size': size, 'center': [self.model_poses[n].position.x,
                                                                             self.model_poses[n].position.y, size[2] / 2]}
                                         for n, size in BUILDINGS.items() if n in self.model_poses]}, f)
            saved += 1
            if saved % 25 == 0:
                self.get_logger().info(f'Собрано {saved}/{n}')

        self.reset_world()
        self.get_logger().info(f'Готово: {saved} кадров в {self.out_dir}')


def main():
    rclpy.init()
    node = FrameCollector()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
