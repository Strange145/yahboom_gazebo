#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, UInt16, Int32, Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

class MicroRosSimBridge(Node):
    def __init__(self):
        super().__init__('microros_sim_bridge')
        self.s1_rad = 0.0
        self.s2_rad = 0.0

        self.bat_pub = self.create_publisher(Float32, '/battery', 10)
        self.create_timer(1.0, self.publish_battery)
        self.cmd_pub = self.create_publisher(Float64MultiArray, '/gimbal_position_controller/commands', 10)

        self.create_subscription(UInt16, '/beep', self.beep_cb, 10)
        self.create_subscription(Int32, '/servo_s1', self.s1_cb, 10)
        self.create_subscription(Int32, '/servo_s2', self.s2_cb, 10)

        self.tl_pubs = {
            1: self.create_publisher(JointTrajectory, '/traffic_light_1/set_joint_trajectory', 10),
            2: self.create_publisher(JointTrajectory, '/traffic_light_2/set_joint_trajectory', 10),
            3: self.create_publisher(JointTrajectory, '/traffic_light_3/set_joint_trajectory', 10),
        }
        self.tl_state_pub = self.create_publisher(String, '/traffic_light_states', 10)
        self.tl_tick = 0
        self.create_timer(1.0, self.update_traffic_lights)

    def publish_battery(self):
        self.bat_pub.publish(Float32(data=12.2))

    def beep_cb(self, msg):
        self.get_logger().info(f'Sim Beep: {msg.data}')

    def s1_cb(self, msg):
        val = float(msg.data)
        self.s1_rad = math.radians(val - 90.0) if 0.0 <= val <= 180.0 else max(-1.57, min(1.57, math.radians(val)))
        self.send_gimbal_cmd()

    def s2_cb(self, msg):
        val = float(msg.data)
        self.s2_rad = math.radians(val - 90.0) if 0.0 <= val <= 180.0 else max(-1.57, min(1.57, math.radians(val)))
        self.send_gimbal_cmd()

    def send_gimbal_cmd(self):
        msg = Float64MultiArray()
        msg.data = [self.s1_rad, self.s2_rad]
        self.cmd_pub.publish(msg)

    def set_light_color(self, idx, color):
        # 0.0 рад = линза повернута наружу (горит), 3.14 рад = убрана внутрь корпуса
        angles = {
            'red':    [0.0, 3.14, 3.14],
            'yellow': [3.14, 0.0, 3.14],
            'green':  [3.14, 3.14, 0.0],
        }
        for jnames in [
            ['red_joint', 'yellow_joint', 'green_joint'],
            [f'traffic_light_{idx}::red_joint', f'traffic_light_{idx}::yellow_joint', f'traffic_light_{idx}::green_joint']
        ]:
            traj = JointTrajectory()
            traj.header.frame_id = 'housing' if '::' not in jnames[0] else f'traffic_light_{idx}::housing'
            traj.joint_names = jnames
            pt = JointTrajectoryPoint()
            pt.positions = angles[color]
            pt.time_from_start = Duration(sec=0, nanosec=50000000)
            traj.points.append(pt)
            self.tl_pubs[idx].publish(traj)

    def update_traffic_lights(self):
        phase = self.tl_tick % 14
        if phase < 5:
            states = ('green', 'red', 'red')
        elif phase < 7:
            states = ('yellow', 'yellow', 'red')
        elif phase < 12:
            states = ('red', 'green', 'green')
        else:
            states = ('yellow', 'yellow', 'yellow')

        for idx, col in enumerate(states, start=1):
            self.set_light_color(idx, col)

        self.tl_state_pub.publish(String(data=f"tl1:{states[0]},tl2:{states[1]},tl3:{states[2]}"))
        self.tl_tick += 1

def main(args=None):
    rclpy.init(args=args)
    node = MicroRosSimBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
