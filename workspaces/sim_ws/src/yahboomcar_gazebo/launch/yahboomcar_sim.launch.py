import os
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
import xacro


def launch_setup(context, *args, **kwargs):
    pkg_gazebo = get_package_share_directory('yahboomcar_gazebo')
    pkg_desc = get_package_share_directory('yahboomcar_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    try:
        turtlebot3_gazebo_share = get_package_share_directory('turtlebot3_gazebo')
        turtlebot3_models_path = os.path.join(turtlebot3_gazebo_share, 'models')
    except Exception:
        turtlebot3_models_path = '/opt/ros/humble/share/turtlebot3_gazebo/models'

    robot_model = context.perform_substitution(LaunchConfiguration('robot_model')).lower()
    if robot_model in ('light', 'lite', 'low', 'performance'):
        xacro_file = os.path.join(pkg_gazebo, 'urdf', 'yahboomcar_light.urdf.xacro')
    else:
        xacro_file = os.path.join(pkg_gazebo, 'urdf', 'yahboomcar_sim.urdf.xacro')

    install_dir = os.path.dirname(pkg_desc)
    gazebo_models_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=[os.environ.get('GAZEBO_MODEL_PATH', ''), ':', install_dir, ':', os.path.join(pkg_gazebo, 'models'), ':', turtlebot3_models_path,
               ':/usr/share/gazebo-11/models']   # пол и солнце для сцены House
    )

    robot_description_config = xacro.process_file(xacro_file).toxml()
    robot_description_config = re.sub(r'<!--.*?-->', '', robot_description_config, flags=re.DOTALL)
    robot_description_config = re.sub(r'\s+', ' ', robot_description_config).strip()
    robot_description_config = robot_description_config.replace('effort="0"', 'effort="10.0"').replace('velocity="0"', 'velocity="5.0"')

    world_file = context.perform_substitution(LaunchConfiguration('world'))
    x_pose = context.perform_substitution(LaunchConfiguration('x_pose'))
    y_pose = context.perform_substitution(LaunchConfiguration('y_pose'))
    yaw = context.perform_substitution(LaunchConfiguration('yaw'))

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world_file, 'verbose': 'true'}.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description_config, 'use_sim_time': True}]
    )
    microros_bridge = Node(package='yahboomcar_gazebo', executable='microros_sim_bridge.py', output='screen')
    gimbal_controller_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['gimbal_position_controller', '--controller-manager', '/controller_manager'], output='screen'
    )
    spawn_entity = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'yahboomcar', '-x', x_pose, '-y', y_pose, '-z', '0.05', '-Y', yaw],
        output='screen'
    )

    nodes = [gazebo_models_path, gazebo, robot_state_publisher, microros_bridge, spawn_entity]
    if robot_model not in ('light', 'lite', 'low', 'performance'):
        nodes.insert(-1, gimbal_controller_spawner)
    return nodes


def generate_launch_description():
    pkg_gazebo = get_package_share_directory('yahboomcar_gazebo')
    declare_world = DeclareLaunchArgument('world', default_value=os.path.join(pkg_gazebo, 'worlds', 'smart_city.world'))
    declare_x = DeclareLaunchArgument('x_pose', default_value='-0.8')
    declare_y = DeclareLaunchArgument('y_pose', default_value='-1.22')
    declare_yaw = DeclareLaunchArgument('yaw', default_value='0.0')
    declare_robot_model = DeclareLaunchArgument(
        'robot_model', default_value='detailed',
        choices=['detailed', 'light', 'lite', 'low', 'performance'],
        description='Модель Yahboom: detailed или light'
    )
    return LaunchDescription([
        declare_world, declare_x, declare_y, declare_yaw, declare_robot_model,
        OpaqueFunction(function=launch_setup)
    ])
