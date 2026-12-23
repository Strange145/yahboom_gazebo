#!/usr/bin/env python3
"""ЛР4, ЛР5: публикует сохранённую карту (YAML + PGM) в /map.

  ros2 run yahboomcar_gazebo map_publisher.py --ros-args -p map_yaml:=/ros2_ws/sim_ws/maps/lr4_map.yaml
Сообщение отправляется один раз с QoS transient local: подписчик должен задать такой же QoS.
"""
import math
import os

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from yahboomcar_tools.grid_map import load_map_yaml


def main():
    rclpy.init()
    node = Node('map_publisher')
    path = node.declare_parameter('map_yaml', '/ros2_ws/sim_ws/maps/lr4_map.yaml').value
    if not os.path.isfile(path):
        node.get_logger().fatal(f'Нет файла карты {path}. Сначала постройте и сохраните карту (ЛР4)')
        raise SystemExit(1)
    pub = node.create_publisher(OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    msg = OccupancyGrid()
    data, msg.info.width, msg.info.height, msg.info.resolution, ox, oy, yaw = load_map_yaml(path)
    msg.header.frame_id = 'map'
    msg.info.origin.position.x, msg.info.origin.position.y = ox, oy
    msg.info.origin.orientation.z, msg.info.origin.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    msg.data = data
    pub.publish(msg)
    node.get_logger().info(f'Карта {path}: {msg.info.width}x{msg.info.height}, {msg.info.resolution:.3f} м/клетка')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
