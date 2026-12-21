#!/usr/bin/env python3
"""Мост для реального робота Yahboom (micro-ROS): то, что в симуляции делает Gazebo.

Агент micro-ROS публикует /odom_raw, /scan, /imu без TF. Обычно TF строит yahboomcar_bringup
в контейнере робота. Узел добавляет:
  * TF odom -> base_footprint по сообщениям /odom_raw, если bringup не запущен (bringup:=none);
  * /camera_info по параметрам камеры, если драйвер камеры робота его не публикует
    (publish_camera_info:=true).

Запускается из robot.sh (команды camera и lr3-lr5) в контейнере робота.
Все топики и TF приходят с робота по сети: ROS_DOMAIN_ID компьютера и робота должны совпадать.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo
from tf2_ros import TransformBroadcaster


class RealRobotBridge(Node):
    def __init__(self):
        super().__init__('real_robot_bridge')
        p = self.declare_parameter
        p('bringup', 'robot')           # robot - TF публикует bringup робота, none - этот узел
        p('odom_topic', '/odom_raw')
        p('odom_frame', 'odom')
        p('base_frame', 'base_footprint')
        p('publish_camera_info', False)
        p('camera_frame', 'camera_link')
        # Камера робота 640×480; fx = 320 / tan 30° при угле обзора 60°, точнее - по калибровке
        p('width', 640)
        p('height', 480)
        p('fx', 554.0)
        p('fy', 554.0)
        p('cx', 320.0)
        p('cy', 240.0)
        self.gp = lambda n: self.get_parameter(n).value

        self.publish_tf = self.gp('bringup') == 'none'
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, self.gp('odom_topic'), self.on_odom, qos_profile_sensor_data)
        self.count = 0
        if self.gp('publish_camera_info'):
            self.info_pub = self.create_publisher(CameraInfo, '/camera_info', 10)
            self.create_timer(0.1, self.publish_info)
        self.create_timer(5.0, self.report)

    def on_odom(self, msg):
        self.count += 1
        if not self.publish_tf:
            return
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        if t.header.stamp.sec == 0 and t.header.stamp.nanosec == 0:
            t.header.stamp = self.get_clock().now().to_msg()   # у части прошивок время не заполнено
        t.header.frame_id = self.gp('odom_frame')
        t.child_frame_id = self.gp('base_frame')
        pos = msg.pose.pose.position
        t.transform.translation.x, t.transform.translation.y = pos.x, pos.y
        t.transform.rotation = msg.pose.pose.orientation
        self.tf.sendTransform(t)

    def publish_info(self):
        m = CameraInfo()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.gp('camera_frame')
        m.width, m.height = self.gp('width'), self.gp('height')
        fx, fy, cx, cy = self.gp('fx'), self.gp('fy'), self.gp('cx'), self.gp('cy')
        m.distortion_model = 'plumb_bob'
        m.d = [0.0] * 5
        m.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        m.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(m)

    def report(self):
        if self.count == 0:
            self.get_logger().warn(f'Нет сообщений {self.gp("odom_topic")}: проверьте агент micro-ROS и ROS_DOMAIN_ID')
        self.count = 0


def main():
    rclpy.init()
    node = RealRobotBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
