"""ЛР5: карта, журналы локализации, маршрута и объектов, RViz2. Узлы студента запускаются отдельно.

  ros2 launch yahboomcar_gazebo lr5_tools.launch.py
Одометрия /odom_noisy здесь по умолчанию без искусственной ошибки.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

RESULTS = '/ros2_ws/sim_ws/lr5_results'


def generate_launch_description():
    sim = {'use_sim_time': True}
    rviz = os.path.join(get_package_share_directory('yahboomcar_gazebo'), 'rviz', 'lr5_search.rviz')
    scale = lambda n: ParameterValue(LaunchConfiguration(n), value_type=float)  # noqa: E731
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='/ros2_ws/sim_ws/maps/lr4_map.yaml'),
        DeclareLaunchArgument('odom_scale_trans', default_value='1.0'),
        DeclareLaunchArgument('odom_scale_rot', default_value='1.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='yahboomcar_gazebo', executable='map_publisher.py', output='screen',
             parameters=[sim, {'map_yaml': LaunchConfiguration('map')}]),
        Node(package='yahboomcar_gazebo', executable='mcl_monitor.py', output='screen',
             parameters=[sim, {'csv_path': f'{RESULTS}/mcl.csv', 'odom_scale_trans': scale('odom_scale_trans'),
                               'odom_scale_rot': scale('odom_scale_rot')}]),
        Node(package='yahboomcar_gazebo', executable='search_monitor.py', output='screen',
             parameters=[sim, {'out_dir': RESULTS}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz], parameters=[sim],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
