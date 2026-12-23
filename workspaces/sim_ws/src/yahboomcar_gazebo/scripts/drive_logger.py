#!/usr/bin/env python3
"""ЛР3: журнал заезда - траектория, состояния координатора и итоговые показатели.

  ros2 run yahboomcar_gazebo drive_logger.py --ros-args -p duration:=120.0
Пишет CSV и PNG (траектория поверх трассы, цвет - состояние) в /ros2_ws/sim_ws/lr3_results/.
"""
import csv
import math
import os
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory

STATE_COLORS = {'lane': '#1f77b4', 'blind': '#ff7f0e', 'stop': '#d62728', 'lost': '#7f7f7f'}


class DriveLogger(Node):
    def __init__(self):
        super().__init__('drive_logger')
        self.declare_parameter('duration', 120.0)
        self.declare_parameter('out', '/ros2_ws/sim_ws/lr3_results/drive')
        # Нижняя прямая трассы: x в этом диапазоне, центр правой полосы y = lane_y
        self.declare_parameter('straight_x', [-0.9, 0.6])
        self.declare_parameter('lane_y', -1.22)
        self.state = ''
        self.rows = []
        self.create_subscription(String, '/lane/state', lambda m: setattr(self, 'state', m.data), 10)
        self.create_subscription(Odometry, '/odom_raw', self.on_odom, 20)

    def on_odom(self, m):
        p = m.pose.pose.position
        self.rows.append((time.time(), p.x, p.y, self.state.split(':')[0], self.state))

    def summary(self):
        rows = [r for r in self.rows if r[3]]
        if len(rows) < 2:
            return None
        length = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(rows, rows[1:]))
        stops = [b for a, b in zip(rows, rows[1:]) if b[3] == 'stop' and a[3] != 'stop']
        lost = sum(1 for a, b in zip(rows, rows[1:]) if b[3] == 'lost' and a[3] != 'lost')
        x0, x1 = self.get_parameter('straight_x').value
        lane_y = self.get_parameter('lane_y').value
        ys = [r[2] for r in rows if x0 <= r[1] <= x1 and abs(r[2] - lane_y) < 0.35 and r[3] == 'lane']
        dev = [y - lane_y for y in ys]
        mean = sum(dev) / len(dev) if dev else float('nan')
        std = math.sqrt(sum((d - mean) ** 2 for d in dev) / len(dev)) if dev else float('nan')
        return {
            'время, с': rows[-1][0] - rows[0][0],
            'путь, м': length,
            'остановок': len(stops),
            'причины остановок': '; '.join(sorted({s[4].split(':', 1)[1].strip().split(' ')[0].rstrip(':') for s in stops})),
            'потерь разметки': lost,
            'смещение от центра полосы на прямой, см': mean * 100,
            'СКО на прямой, см': std * 100,
        }

    def save(self):
        out = self.get_parameter('out').value
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out + '.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'state', 'info'])
            w.writerows(self.rows)
        s = self.summary()
        if s:
            for k, v in s.items():
                self.get_logger().info(f'{k}: {v:.2f}' if isinstance(v, float) else f'{k}: {v}')
        self.plot(out + '.png')
        self.get_logger().info(f'Сохранено: {out}.csv, {out}.png')

    def plot(self, path):
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8.4, 6.4))
        sim = True
        try:
            tex = os.path.join(get_package_share_directory('yahboomcar_gazebo'),
                               'models/smart_city_track/materials/textures/track_tex.jpg')
            # текстура повёрнута на 90°: так её кладёт на трассу Gazebo
            ax.imshow(plt.imread(tex).swapaxes(0, 1)[:, ::-1], extent=(-2.1, 2.1, -1.6, 1.6))
        except Exception:
            sim = False                 # реальный робот: подложки нет, масштаб по траектории
        for st, color in STATE_COLORS.items():
            pts = [(r[1], r[2]) for r in self.rows if r[3] == st]
            if pts:
                ax.scatter([p[0] for p in pts], [p[1] for p in pts], s=3, c=color, label=st)
        if self.rows:
            ax.plot(self.rows[0][1], self.rows[0][2], 'w^', ms=6, mec='k', label='старт')
        if sim:
            ax.set_xlim(-2.1, 2.1)
            ax.set_ylim(-1.6, 1.6)
        ax.set_aspect('equal')
        ax.set_xlabel('x, м')
        ax.set_ylabel('y, м')
        ax.legend(loc='upper left', fontsize=8, markerscale=2)
        ax.set_title('Траектория робота (цвет - состояние координатора)')
        fig.tight_layout()
        fig.savefig(path, dpi=110)


def main():
    rclpy.init()
    node = DriveLogger()
    end = time.time() + node.get_parameter('duration').value
    node.get_logger().info('Запись заезда...')
    try:
        while rclpy.ok() and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    node.save()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
