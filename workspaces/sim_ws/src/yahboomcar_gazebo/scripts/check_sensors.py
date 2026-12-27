#!/usr/bin/env python3
"""Проверка данных реального робота для robot.sh check: топики, время в сообщениях, параметры камеры."""
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, LaserScan

rclpy.init()
node = rclpy.create_node('check_sensors')
got = {}
node.create_subscription(LaserScan, '/scan', lambda m: got.setdefault('scan', (time.time(), m)),
                         qos_profile_sensor_data)
node.create_subscription(CameraInfo, '/camera_info', lambda m: got.setdefault('info', (time.time(), m)),
                         qos_profile_sensor_data)
end = time.time() + 6.0
while time.time() < end and (len(got) < 2 or time.time() < end - 3.0):
    rclpy.spin_once(node, timeout_sec=0.1)

ok = True


def report(good, text):
    global ok
    ok = ok and good
    print(('  [OK]   ' if good else '  [НЕТ]  ') + text)


for topic in ('/scan', '/odom_raw', '/imu', '/image_raw', '/camera_info'):
    report(node.count_publishers(topic) > 0, f'топик {topic}')
report(node.count_subscribers('/cmd_vel') > 0, 'топик /cmd_vel: плата принимает команды')
if 'scan' in got:
    t, m = got['scan']
    lag = t - m.header.stamp.sec - m.header.stamp.nanosec * 1e-9
    report(abs(lag) < 1.0, f'время в /scan отличается от часов робота на {lag:.1f} с'
           + ('' if abs(lag) < 1.0 else ': нажмите RESET на плате управления'))
else:
    report(False, 'нет сообщений /scan: нажмите RESET на плате управления')
if 'info' in got:
    fx = got['info'][1].k[0]
    report(fx > 0, f'фокусное расстояние в /camera_info: {fx:.0f} px')
else:
    report(False, 'нет сообщений /camera_info')
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
