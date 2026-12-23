"""ЛР4, заготовка: фильтр частиц.

Готово: параметры, подписки, публикации, TF, начальное облако, условие запуска шага.
Допишите функции с пометкой TODO в порядке из п. 4.7. Узел запускается и с пустыми функциями:
облако тогда стоит на месте.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformListener
from yahboomcar_tools.grid_map import GridMap

PARAMS = {'num_particles': 500, 'num_beams': 40, 'alpha1': 0.1, 'alpha2': 0.1, 'alpha3': 0.1, 'alpha4': 0.1,
          'sigma_hit': 0.2, 'z_hit': 0.9, 'z_rand': 0.1, 'init_mode': 'pose',
          'initial_x': -0.8, 'initial_y': -1.22, 'initial_yaw': 0.0, 'initial_std_xy': 0.3, 'initial_std_yaw': 0.3,
          'update_min_d': 0.05, 'update_min_a': 0.1}


def wrap(a):
    """Угол в диапазоне от -pi до pi; число или массив."""
    return np.arctan2(np.sin(a), np.cos(a))


class ParticleFilter:
    """Алгоритм без ROS. self.p - массив N x 3 (x, y, yaw), self.w - веса, сумма равна 1."""

    def __init__(self, grid, cfg):
        self.grid, self.cfg, self.n = grid, cfg, cfg['num_particles']
        self.rng = np.random.default_rng()
        self.w = np.full(self.n, 1 / self.n)

    def init_pose(self, pose, std_xy, std_yaw):
        self.p = np.array(pose) + self.rng.normal(size=(self.n, 3)) * [std_xy, std_xy, std_yaw]
        self.w = np.full(self.n, 1 / self.n)

    def init_global(self):
        self.p = self.grid.sample_free(self.n, self.rng)
        self.w = np.full(self.n, 1 / self.n)

    # Шаг 1. Движение
    def predict(self, a, b):
        """Сдвинуть частицы: a и b - прошлая и новая позы (x, y, yaw) по одометрии."""
        # TODO

    # Шаг 2. Датчик
    def update(self, r, angles, laser, range_max):
        """Пересчитать веса: r, angles - лучи скана, laser - поза лидара (x, y, yaw) на роботе."""
        # TODO

    def estimate(self):
        """Оценка: ((x, y, yaw), ковариация 3 x 3) или None, пока функция не написана."""
        # TODO
        return None

    # Шаг 3. Ресэмплинг
    def neff(self):
        """Эффективное число частиц."""
        # TODO
        return self.n

    def resample(self):
        """Ресэмплинг низкой дисперсии; после него веса одинаковы."""
        # TODO


def map_to_odom(estimate, base):
    """Шаг 2. Поза рамы odom в раме map (x, y, yaw).

    estimate - поза робота в раме map, base - поза робота в раме odom.
    """
    # TODO
    return None


class ParticleFilterNode(Node):
    def __init__(self):
        super().__init__('particle_filter')
        self.cfg = {n: self.declare_parameter(n, v).value for n, v in PARAMS.items()}
        odom_topic = self.declare_parameter('odom_topic', '/odom_noisy').value
        self.pf = self.odom = self.last = self.laser = self.map_odom = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_pub = TransformBroadcaster(self)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, '/mcl/pose', 10)
        self.pub_cloud = self.create_publisher(PoseArray, '/mcl/particles', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 50)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initialpose, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_map(self, msg):
        self.pf = ParticleFilter(GridMap.from_msg(msg), self.cfg)
        if self.cfg['init_mode'] == 'global':
            self.pf.init_global()
        else:
            self.pf.init_pose([self.cfg['initial_x'], self.cfg['initial_y'], self.cfg['initial_yaw']],
                              self.cfg['initial_std_xy'], self.cfg['initial_std_yaw'])
        self.last = None
        self.get_logger().info(f'Карта получена, частиц: {self.pf.n}')

    def on_odom(self, msg):
        self.odom = pose_of(msg.pose.pose.position, msg.pose.pose.orientation)

    def on_initialpose(self, msg):
        if self.pf:
            self.pf.init_pose(pose_of(msg.pose.pose.position, msg.pose.pose.orientation),
                              self.cfg['initial_std_xy'], self.cfg['initial_std_yaw'])
            self.last = None

    def lookup(self, target, source):
        """Поза рамы source в раме target по TF или None."""
        try:
            t = self.tf_buffer.lookup_transform(target, source, Time()).transform
        except Exception as e:
            self.get_logger().warn(f'TF {target} -> {source}: {e}', throttle_duration_sec=5.0)
            return None
        return pose_of(t.translation, t.rotation)

    def on_scan(self, scan):
        if self.pf is None or self.odom is None:
            return
        self.laser = self.laser or self.lookup('base_footprint', scan.header.frame_id)
        base = self.lookup('odom', 'base_footprint')
        if self.laser is None or base is None:
            return
        if self.last is None or self.moved():
            self.step(scan, base)
        if self.map_odom is not None:
            self.send_tf(scan.header.stamp)

    def moved(self):
        d = math.hypot(self.odom[0] - self.last[0], self.odom[1] - self.last[1])
        return d > self.cfg['update_min_d'] or abs(wrap(self.odom[2] - self.last[2])) > self.cfg['update_min_a']

    def step(self, scan, base):
        """Один шаг фильтра: движение, датчик, оценка, ресэмплинг."""
        self.pf.predict(self.last or self.odom, self.odom)
        self.last = self.odom
        r = np.array(scan.ranges)
        angles = scan.angle_min + scan.angle_increment * np.arange(len(r))
        every = max(1, len(r) // self.cfg['num_beams'])
        r, angles = r[::every], angles[::every]
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        if ok.any():
            self.pf.update(r[ok], angles[ok], self.laser, scan.range_max)
        result, neff = self.pf.estimate(), self.pf.neff()
        if neff < self.pf.n / 2:
            self.pf.resample()
        if result is not None:
            self.map_odom = map_to_odom(result[0], base)
            self.publish_pose(scan.header.stamp, *result)
        self.publish_cloud(scan.header.stamp)
        self.get_logger().info(f'Neff = {neff:.0f} из {self.pf.n}', throttle_duration_sec=2.0)

    def send_tf(self, stamp):
        t = TransformStamped()
        t.header.stamp = (Time.from_msg(stamp) + Duration(seconds=0.1)).to_msg()
        t.header.frame_id, t.child_frame_id = 'map', 'odom'
        x, y, yaw = map(float, self.map_odom)
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf_pub.sendTransform(t)

    def publish_pose(self, stamp, pose, cov):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp, msg.header.frame_id = stamp, 'map'
        msg.pose.pose = to_pose(pose)
        full = np.zeros((6, 6))
        full[np.ix_([0, 1, 5], [0, 1, 5])] = cov
        msg.pose.covariance = full.ravel().tolist()
        self.pub_pose.publish(msg)

    def publish_cloud(self, stamp):
        cloud = PoseArray()
        cloud.header.stamp, cloud.header.frame_id = stamp, 'map'
        cloud.poses = [to_pose(q) for q in self.pf.p]
        self.pub_cloud.publish(cloud)


def pose_of(position, q):
    return position.x, position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def to_pose(p):
    pose = Pose()
    pose.position.x, pose.position.y = float(p[0]), float(p[1])
    pose.orientation.z, pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
    return pose


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # по Ctrl+C узел успеет закончить работу
    node = ParticleFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
