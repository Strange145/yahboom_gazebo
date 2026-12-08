#!/usr/bin/env python3
import time
import math
import cv2
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32
from cv_bridge import CvBridge

class AutoDriveRecorder(Node):
    def __init__(self, video_path="/ros2_ws/sim_ws/test_drive.mp4"):
        super().__init__('auto_drive_recorder')
        self.bridge = CvBridge()
        self.video_path = video_path
        self.writer = None
        self.frame_count = 0

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.min_front_dist = 99.0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.s1_pub = self.create_publisher(Int32, '/servo_s1', 10)
        self.s2_pub = self.create_publisher(Int32, '/servo_s2', 10)

        self.create_subscription(Image, '/image_raw', self.img_cb, 10)
        self.create_subscription(Odometry, '/odom_raw', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def scan_cb(self, msg):
        # Берем сектор перед роботом (первые 20 и последние 20 лучей при 360 отсчетах)
        n = len(msg.ranges)
        if n > 40:
            front = list(msg.ranges[:20]) + list(msg.ranges[-20:])
            valid = [r for r in front if msg.range_min < r < msg.range_max]
            self.min_front_dist = min(valid) if valid else 99.0

    def img_cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.writer is None:
            h, w, _ = frame.shape
            fourcc = cv2.VideoWriter_fourcc(*'mp4v')
            self.writer = cv2.VideoWriter(self.video_path, fourcc, 20.0, (w, h))

        # Наложение телеметрии в кадр
        hud = f"Pos: ({self.x:.2f}, {self.y:.2f}) | Yaw: {math.degrees(self.yaw):.0f} deg | Lidar: {self.min_front_dist:.2f}m"
        cv2.rectangle(frame, (5, 5), (635, 32), (0, 0, 0), -1)
        cv2.putText(frame, hud, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

        self.writer.write(frame)
        self.frame_count += 1

    def drive_step(self, lin_x, ang_z, duration, label=""):
        self.get_logger().info(f"Этап: {label} (v={lin_x}, w={ang_z}, t={duration}s)")
        twist = Twist()
        end_t = time.time() + duration
        while time.time() < end_t and rclpy.ok():
            # Защита от столкновения по лидару
            if lin_x > 0 and self.min_front_dist < 0.25:
                self.get_logger().warn(f"Препятствие в {self.min_front_dist:.2f}м! Торможение.")
                twist.linear.x = 0.0
                twist.angular.z = 0.0
            else:
                twist.linear.x = float(lin_x)
                twist.angular.z = float(ang_z)
            self.cmd_pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.04)

    def run(self):
        # Ждем первый кадр с камеры
        while self.writer is None and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

        # Выставляем камеру прямо
        self.s1_pub.publish(Int32(data=90))
        self.s2_pub.publish(Int32(data=85))

        # 1. Проезд по нижней прямой мимо светофора и знака STOP
        self.drive_step(0.28, 0.0, 5.5, "Прямая мимо светофора и STOP")
        # 2. Плавный поворот налево на правую дорогу
        self.drive_step(0.18, 0.85, 1.9, "Поворот налево на правую полосу")
        # 3. Проезд вдоль знаков 60, 40, 20 с легким осмотром камерой
        self.s1_pub.publish(Int32(data=70))
        self.drive_step(0.28, 0.0, 4.5, "Прямая вдоль знаков 60 -> 40 -> 20")
        self.s1_pub.publish(Int32(data=90))
        # 4. Поворот налево в верхнюю петлю
        self.drive_step(0.18, 0.85, 2.0, "Вход в верхний поворот")
        self.drive_step(0.22, 0.0, 2.5, "Завершение тестового участка")

        # Полная остановка
        self.drive_step(0.0, 0.0, 0.5, "Остановка")
        if self.writer:
            self.writer.release()
        self.get_logger().info(f"Видео сохранено: {self.video_path} (кадров: {self.frame_count})")

def main():
    rclpy.init()
    node = AutoDriveRecorder()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
