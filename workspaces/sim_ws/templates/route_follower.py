"""ЛР5, заготовка: движение по маршруту на карте.

Готово: параметры, подписки, публикации, поза робота из TF, точки маршрута через 5 см.
Допишите функции с пометкой TODO. Пока они пустые, робот стоит.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

# Короткий отрезок для проверки; составьте свой маршрут
PARAMS = {'route': '-0.8,-1.22 0.3,-1.22', 'loop': False, 'speed': 0.12, 'lookahead': 0.30, 'max_angular': 1.2,
          'obstacle_distance': 0.20, 'stop_on_target': False,
          'wait_detector': False}         # True: стоять, пока детектор не загрузил модель


class RouteFollower(Node):
    def __init__(self):
        super().__init__('route_follower')
        for name, value in PARAMS.items():
            setattr(self, name, self.declare_parameter(name, value).value)
        corners = [tuple(map(float, s.split(','))) for s in self.route.split()]
        if self.loop:
            corners.append(corners[0])
        parts = [np.linspace(a, b, max(1, int(math.dist(a, b) / 0.05)), endpoint=False)
                 for a, b in zip(corners, corners[1:])]
        self.points = np.vstack(parts + [[corners[-1]]])   # M x 2, точки маршрута по порядку
        self.index = 0                   # номер ближайшей к роботу точки маршрута
        self.front = math.inf            # расстояние до препятствия впереди, м
        self.found = None                # текст из /objects/found
        self.ready = not self.wait_detector
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_state = self.create_publisher(String, '/route/state', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_path = self.create_publisher(Path, '/route/path', latched)
        self.pub_path.publish(self.path_message(corners))
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/objects/found', self.on_found, 10)
        self.create_subscription(String, '/yolo/detections', self.on_detections, 10)
        self.create_timer(0.1, self.step)

    @staticmethod
    def path_message(corners):
        path = Path()
        path.header.frame_id = 'map'
        for x, y in corners:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x, p.pose.position.y = x, y
            path.poses.append(p)
        return path

    def on_found(self, msg):
        self.found = msg.data

    def on_detections(self, msg):
        self.ready = True

    def on_scan(self, msg):
        # TODO: наименьшая дальность в секторе впереди робота (как в ЛР1) -> self.front
        pass

    def robot_pose(self):
        """Поза робота на карте (x, y, yaw) или None, если фильтр частиц ещё не дал TF."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time()).transform
        except Exception:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def goal_point(self, x, y):
        """Обновить self.index и вернуть точку упреждения (п. 2.2)."""
        # TODO
        return None

    def control(self, x, y, yaw):
        """(состояние, скорость, угловая скорость); состояния: drive, obstacle, target, done."""
        # TODO
        return 'wait: control() не написана', 0.0, 0.0

    def step(self):
        pose = self.robot_pose()
        if pose is None:
            state, v, omega = 'wait: нет TF map -> base_footprint', 0.0, 0.0
        elif not self.ready:
            state, v, omega = 'wait: нет /yolo/detections', 0.0, 0.0
        else:
            state, v, omega = self.control(*pose)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(omega)
        self.pub.publish(cmd)
        self.pub_state.publish(String(data=state))
        self.get_logger().info(state, throttle_duration_sec=2.0)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # по Ctrl+C узел успеет закончить работу
    node = RouteFollower()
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
