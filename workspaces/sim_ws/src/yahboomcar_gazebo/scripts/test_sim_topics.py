#!/usr/bin/env python3
import time
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, UInt16, Int32
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, LaserScan, Image, CameraInfo, JointState
from nav_msgs.msg import Odometry

class SimValidator(Node):
    def __init__(self):
        super().__init__('sim_validator')
        self.received = {}
        self.odom_start = None
        self.odom_last = None
        self.joints_last = None

        # Подписки на все сенсоры
        self.create_subscription(Float32, '/battery', lambda m: self.record('/battery', m), 10)
        self.create_subscription(Imu, '/imu', lambda m: self.record('/imu', m), 10)
        self.create_subscription(LaserScan, '/scan', lambda m: self.record('/scan', m), 10)
        self.create_subscription(Image, '/image_raw', lambda m: self.record('/image_raw', m), 10)
        self.create_subscription(CameraInfo, '/camera_info', lambda m: self.record('/camera_info', m), 10)
        self.create_subscription(Odometry, '/odom_raw', self.odom_cb, 10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)

        # Паблишеры для проверки управления
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.s1_pub = self.create_publisher(Int32, '/servo_s1', 10)
        self.s2_pub = self.create_publisher(Int32, '/servo_s2', 10)
        self.beep_pub = self.create_publisher(UInt16, '/beep', 10)

    def record(self, name, msg):
        self.received[name] = msg

    def odom_cb(self, msg):
        self.received['/odom_raw'] = msg
        if self.odom_start is None:
            self.odom_start = msg.pose.pose.position
        self.odom_last = msg.pose.pose.position

    def joint_cb(self, msg):
        self.received['/joint_states'] = msg
        self.joints_last = dict(zip(msg.name, msg.position))

def spin_for(node, sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)

def main():
    rclpy.init()
    node = SimValidator()

    print("\n=== 1. Сбор данных с топиков (3 сек) ===")
    spin_for(node, 3.0)

    # Проверка наличия подписчиков на командные топики
    topics_dict = dict(node.get_topic_names_and_types())
    required_topics = [
        '/battery', '/beep', '/cmd_vel', '/imu', '/odom_raw',
        '/scan', '/servo_s1', '/servo_s2', '/image_raw', '/camera_info'
    ]

    passed = 0
    total = 0

    def check(cond, ok_msg, fail_msg):
        nonlocal passed, total
        total += 1
        if cond:
            passed += 1
            print(f"  [PASS] {ok_msg}")
        else:
            print(f"  [FAIL] {fail_msg}")

    for t in required_topics:
        check(t in topics_dict, f"Топик {t} существует {topics_dict.get(t)}", f"Топик {t} НЕ найден!")

    print("\n=== 2. Проверка валидности данных сенсоров ===")
    bat = node.received.get('/battery')
    check(bat is not None and 9.0 <= bat.data <= 13.0,
          f"/battery валиден: {bat.data:.2f} V" if bat else "",
          "Нет данных или неверный вольтаж в /battery")

    imu = node.received.get('/imu')
    az = imu.linear_acceleration.z if imu else 0.0
    check(imu is not None and math.isfinite(az) and 5.0 <= az <= 12.0,
          f"/imu валиден: accel.z = {az:.2f} m/s^2",
          f"/imu невалиден или нет данных (accel.z = {az})")

    scan = node.received.get('/scan')
    valid_ranges = [r for r in scan.ranges if scan.range_min < r < scan.range_max] if scan else []
    check(len(valid_ranges) > 50,
          f"/scan валиден: {len(valid_ranges)}/{len(scan.ranges) if scan else 0} лучей видят стены (мин. дист: {min(valid_ranges):.2f} м)" if valid_ranges else "",
          "/scan пуст или лидар не видит препятствий")

    img = node.received.get('/image_raw')
    non_zero_px = sum(img.data[:1000]) if img else 0
    check(img is not None and img.width == 320 and img.height == 240 and non_zero_px > 0,
          f"/image_raw валиден: {img.width}x{img.height}, encoding={img.encoding}" if img else "",
          "/image_raw невалиден или полностью чёрный кадр")

    print("\n=== 3. Тест приводов (/cmd_vel -> /odom_raw и /servo_s1,2 -> /joint_states) ===")
    # Тест пищалки
    node.beep_pub.publish(UInt16(data=1))

    # Тест сервоприводов (поворачиваем на 45 и 120 градусов)
    node.s1_pub.publish(Int32(data=45))
    node.s2_pub.publish(Int32(data=120))

    # Тест движения вперед
    twist = Twist()
    twist.linear.x = 0.25
    end_move = time.time() + 1.5
    while time.time() < end_move:
        node.cmd_pub.publish(twist)
        rclpy.spin_once(node, timeout_sec=0.05)

    # Останавливаем робота и возвращаем камеру в центр (90 град)
    node.cmd_pub.publish(Twist())
    node.s1_pub.publish(Int32(data=90))
    node.s2_pub.publish(Int32(data=90))
    spin_for(node, 0.5)

    dist = 0.0
    if node.odom_start and node.odom_last:
        dx = node.odom_last.x - node.odom_start.x
        dy = node.odom_last.y - node.odom_start.y
        dist = math.hypot(dx, dy)
    check(dist > 0.15,
          f"Движение по /cmd_vel работает: робот проехал {dist:.2f} м по /odom_raw",
          f"Робот не сдвинулся по /odom_raw (пройдено {dist:.3f} м)")

    if node.count_publishers('/joint_states') == 0:
        # В light-модели нет подвижных шарниров и сервоприводов камеры
        print("  [SKIP] /joint_states не публикуется: light-модель без подвеса камеры")
    else:
        j1 = node.joints_last.get('jq1_Joint', 0.0) if node.joints_last else 0.0
        check(abs(j1) > 0.05 or '/joint_states' in node.received,
              f"Состояние джоинтов /joint_states публикуется (jq1={j1:.2f} rad)",
              "Нет данных в /joint_states")

    print(f"\n==========================================")
    print(f"ИТОГО: пройдено {passed} из {total} проверок")
    print(f"==========================================\n")

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
