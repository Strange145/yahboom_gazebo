"""ЛР3, заготовка: движение по разметке с остановками.

Готово: параметры, подписки, публикации, остановка при выходе.
Допишите функции с пометкой TODO. Пока они пустые, робот стоит.
"""
import json
import math

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

# Пороги здесь ничего не отсекают: подберите их по записи из п. 4.1
PARAMS = {'speed': 0.12, 'blind_speed': 0.08, 'blind_timeout': 6.0, 'kp': 1.0, 'kd': 0.0, 'slow_gain': 0.0,
          'max_angular': 1.2, 'target_x': 0.5, 'roi_top': 0.0, 'min_area': 0.0, 'max_area': 1e9,
          'corridor_max': 1.0, 'focal_px': 277.0, 'stop_distance': 0.5, 'stop_pause': 3.0,
          'light_min_height': 45.0, 'pedestrian_distance': 0.45, 'obstacle_distance': 0.20}


class LaneFollower(Node):
    def __init__(self):
        super().__init__('lane_follower')
        for name, value in PARAMS.items():
            setattr(self, name, self.declare_parameter(name, value).value)   # self.kp, self.kd, ...
        self.frame = None                # последний кадр, BGR
        self.front = math.inf            # расстояние до препятствия впереди, м
        self.last_msg = None             # время последнего сообщения детектора
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_state = self.create_publisher(String, '/lane/state', 10)
        self.pub_debug = self.create_publisher(Image, '/lane/debug_image', 1)
        self.create_subscription(Image, '/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/yolo/detections', self.on_detections, 10)
        self.create_timer(0.2, self.watchdog)

    def on_image(self, msg):
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        self.frame = img if msg.encoding == 'bgr8' else img[:, :, ::-1]

    def on_scan(self, msg):
        # TODO: наименьшая дальность в секторе впереди робота (как в ЛР1) -> self.front
        pass

    def lane_error(self, objects, w, h):
        """Ошибка e по осевой линии (пп. 2.2, 2.3) или None, если подходящей рамки нет."""
        # TODO
        return None

    def lane_control(self, objects, w, h, now):
        """Движение по разметке: ('lane' | 'blind' | 'lost', скорость, угловая скорость) (пп. 2.3, 2.4)."""
        # TODO
        return 'lost', 0.0, 0.0

    def stop_reason(self, objects, now):
        """Причина остановки строкой или None: STOP, светофор, пешеход, препятствие (п. 2.5)."""
        # TODO
        return None

    def watchdog(self):
        # TODO: остановить робота, если с self.last_msg прошло больше 1 с
        pass

    def on_detections(self, msg):
        data = json.loads(msg.data)
        self.last_msg = self.get_clock().now()
        objects, w, h, now = data['objects'], data['width'], data['height'], data['stamp']
        cmd = Twist()
        reason = self.stop_reason(objects, now)
        state, v, omega = self.lane_control(objects, w, h, now)
        if reason:
            state = 'stop'
        else:
            cmd.linear.x, cmd.angular.z = float(v), float(omega)
        self.pub.publish(cmd)
        self.pub_state.publish(String(data=f'{state}: {reason or ""}'))
        self.get_logger().info(f'{state}: {reason or ""}', throttle_duration_sec=1.0)
        if self.frame is not None:
            self.publish_debug(objects, state)

    def publish_debug(self, objects, state):
        img = np.ascontiguousarray(self.frame).copy()
        for o in objects:
            x1, y1, x2, y2 = map(int, o['bbox'])
            cv2.rectangle(img, (x1, y1), (x2, y2), (160, 160, 160), 1)
        cv2.putText(img, state, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        # TODO: выбранная рамка другим цветом, границы фильтров, ошибка e
        h, w = img.shape[:2]
        self.pub_debug.publish(Image(height=h, width=w, encoding='bgr8', step=3 * w, data=img.tobytes()))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # по Ctrl+C узел успеет закончить работу
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
