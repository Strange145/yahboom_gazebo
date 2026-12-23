"""ЛР5, заготовка: карта объектов по детекциям камеры.

Готово: параметры, подписки, публикации, поза камеры на время съёмки кадра.
Допишите функции с пометкой TODO. Пока они пустые, карта объектов пуста.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

HEIGHT = {'stop': 0.06, 'speed_limit': 0.06, 'pedestrian_crossing': 0.06, 'road_works': 0.06,
          'traffic_light': 0.14, 'pedestrian': 0.14}       # высота объекта, м
PARAMS = {'max_range': 1.5, 'min_box': 6.0, 'edge_margin': 3.0, 'merge_radius': 0.35, 'min_hits': 3, 'target': 'none'}


class ObjectMapper(Node):
    def __init__(self):
        super().__init__('object_mapper')
        for name, value in PARAMS.items():
            setattr(self, name, self.declare_parameter(name, value).value)
        self.k = None                    # матрица камеры: fx = k[0], cx = k[2], fy = k[4], cy = k[5]
        self.objects = []                # накопленные объекты, структуру выберите сами
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(String, '/objects/map', 10)
        self.pub_found = self.create_publisher(String, '/objects/found', 10)
        self.create_subscription(CameraInfo, '/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(String, '/yolo/detections', self.on_detections, 10)

    def on_info(self, msg):
        self.k = msg.k

    def camera_pose(self, stamp):
        """Поза камеры на карте (x, y, yaw) в момент stamp или None."""
        when = Time(nanoseconds=int(stamp * 1e9), clock_type=self.get_clock().clock_type)
        try:
            t = self.tf_buffer.lookup_transform('map', 'camera_link', when).transform
        except Exception as e:
            self.get_logger().warn(f'{e}', throttle_duration_sec=5.0)
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def locate(self, label, bbox, camera, width):
        """Координаты объекта на карте (x, y) или None, если рамка не подходит (п. 2.3)."""
        # TODO
        return None

    def add(self, label, x, y):
        """Отнести наблюдение к известному объекту или завести новый (п. 2.4)."""
        # TODO

    def confirmed(self):
        """Подтверждённые объекты: список словарей с ключами label, x, y, hits."""
        # TODO
        return []

    def on_detections(self, msg):
        data = json.loads(msg.data)
        camera = self.camera_pose(data['stamp']) if self.k is not None else None
        if camera is None:
            return
        for o in data['objects']:
            if o['label'] in HEIGHT:
                point = self.locate(o['label'], o['bbox'], camera, data['width'])
                if point is not None:
                    self.add(o['label'], *point)
        good = self.confirmed()
        self.pub.publish(String(data=json.dumps(good)))
        for g in good:
            if g['label'] == self.target:
                self.pub_found.publish(String(data=f'{g["label"]} ({g["x"]:.2f}, {g["y"]:.2f})'))
                break


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # по Ctrl+C узел успеет закончить работу
    node = ObjectMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
