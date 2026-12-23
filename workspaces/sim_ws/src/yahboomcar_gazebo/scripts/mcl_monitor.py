#!/usr/bin/env python3
"""ЛР4: одометрия с ошибкой и независимая оценка фильтра частиц студента.

Одометрия planar_move в Gazebo идеальна, поэтому /odom_raw служит эталоном. Узел публикует
/odom_noisy - ту же одометрию с систематической ошибкой (путь ×odom_scale_trans, поворот
×odom_scale_rot), как у робота с неточно откалиброванными колёсами. Её и получает фильтр.

Подписки:   /odom_raw, /mcl/pose (PoseWithCovarianceStamped, время - время скана)
Публикации: /odom_noisy, /mcl/error, /mcl/path, /mcl/dead_reckoning_path, /mcl/ground_truth_path
Журнал:     csv_path, графики строит plot_mcl_log.py
"""
import csv
import math
import os
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pose_of(p):
    q = p.orientation
    return (p.position.x, p.position.y,
            math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


class MclMonitor(Node):
    def __init__(self):
        super().__init__('mcl_monitor')
        self.kt = self.declare_parameter('odom_scale_trans', 1.05).value
        self.kr = self.declare_parameter('odom_scale_rot', 1.10).value
        path = self.declare_parameter('csv_path', '/ros2_ws/sim_ws/lr4_results/mcl.csv').value
        self.prev = self.noisy = None
        self.history = deque(maxlen=400)      # (t, эталон, одометрия с ошибкой)
        self.last_log = 0.0
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        self.file = open(path, 'w', newline='', buffering=1)
        self.csv = csv.writer(self.file, lineterminator='\n')
        self.csv.writerow(['t', 'gt_x', 'gt_y', 'gt_yaw', 'mcl_x', 'mcl_y', 'mcl_yaw', 'dr_x', 'dr_y', 'dr_yaw',
                           'mcl_err', 'mcl_err_yaw', 'dr_err', 'std_xy'])
        self.pub_odom = self.create_publisher(Odometry, '/odom_noisy', 20)
        self.pub_err = self.create_publisher(Float64, '/mcl/error', 10)
        self.paths = {k: (Path(), self.create_publisher(Path, f'/mcl/{k}', 10))
                      for k in ('path', 'dead_reckoning_path', 'ground_truth_path')}
        self.create_subscription(Odometry, '/odom_raw', self.on_odom, 50)
        self.create_subscription(PoseWithCovarianceStamped, '/mcl/pose', self.on_pose, 20)
        self.get_logger().info(f'Ошибка одометрии: путь ×{self.kt}, поворот ×{self.kr}. Журнал: {path}')

    def on_odom(self, msg):
        now = pose_of(msg.pose.pose)
        if self.prev is None:
            self.noisy = now
        else:
            c, s = math.cos(self.prev[2]), math.sin(self.prev[2])
            dx, dy = now[0] - self.prev[0], now[1] - self.prev[1]
            fwd, side = self.kt * (c * dx + s * dy), self.kt * (-s * dx + c * dy)
            x, y, th = self.noisy
            self.noisy = (x + math.cos(th) * fwd - math.sin(th) * side,
                          y + math.sin(th) * fwd + math.cos(th) * side,
                          wrap(th + self.kr * wrap(now[2] - self.prev[2])))
        self.prev = now
        self.history.append((Time.from_msg(msg.header.stamp).nanoseconds * 1e-9, now, self.noisy))
        out = Odometry()
        out.header, out.child_frame_id, out.twist = msg.header, msg.child_frame_id, msg.twist
        out.pose.pose.position.x, out.pose.pose.position.y = self.noisy[0], self.noisy[1]
        out.pose.pose.orientation.z = math.sin(self.noisy[2] / 2)
        out.pose.pose.orientation.w = math.cos(self.noisy[2] / 2)
        self.pub_odom.publish(out)

    def on_pose(self, msg):
        if not self.history:
            return
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        t_odom, gt, dr = min(self.history, key=lambda h: abs(h[0] - t))
        if abs(t_odom - t) > 0.5:
            self.get_logger().warn('Время /mcl/pose не совпадает со временем одометрии: '
                                   'поставьте в заголовок время скана', throttle_duration_sec=5.0)
            return
        est, cov = pose_of(msg.pose.pose), msg.pose.covariance
        err, dr_err = math.dist(est[:2], gt[:2]), math.dist(dr[:2], gt[:2])
        err_yaw, std = abs(wrap(est[2] - gt[2])), math.sqrt(max(cov[0] + cov[7], 0.0))
        self.csv.writerow([f'{v:.4f}' for v in (t, *gt, *est, *dr, err, err_yaw, dr_err, std)])
        self.pub_err.publish(Float64(data=err))
        for key, pose in (('path', est), ('dead_reckoning_path', dr), ('ground_truth_path', gt)):
            path, pub = self.paths[key]
            ps = PoseStamped()
            ps.header.stamp, ps.header.frame_id = msg.header.stamp, 'map'
            ps.pose.position.x, ps.pose.position.y = pose[0], pose[1]
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
            path.header = ps.header
            path.poses = path.poses[-3000:] + [ps]
            pub.publish(path)
        if t - self.last_log >= 2.0:
            self.last_log = t
            self.get_logger().info(f'ошибка фильтра {err:.3f} м / {math.degrees(err_yaw):.1f}°, '
                                   f'одометрии {dr_err:.3f} м, разброс частиц {std:.3f} м')


def main():
    rclpy.init()
    node = MclMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.file.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
