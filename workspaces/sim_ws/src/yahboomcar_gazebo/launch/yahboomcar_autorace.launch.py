import os
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_gazebo = get_package_share_directory('yahboomcar_gazebo')
    pkg_desc = get_package_share_directory('yahboomcar_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    install_dir = os.path.dirname(pkg_desc)
    gazebo_models_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=[
            os.environ.get('GAZEBO_MODEL_PATH', ''), ':',
            install_dir, ':',
            os.path.join(pkg_gazebo, 'models')
        ]
    )

    xacro_file = os.path.join(pkg_gazebo, 'urdf', 'yahboomcar_sim.urdf.xacro')
    robot_description_config = xacro.process_file(xacro_file).toxml()
    robot_description_config = re.sub(r'<!--.*?-->', '', robot_description_config, flags=re.DOTALL)
    robot_description_config = re.sub(r'\s+', ' ', robot_description_config).strip()
    robot_description_config = robot_description_config.replace('effort="0"', 'effort="10.0"').replace('velocity="0"', 'velocity="5.0"')

    world_file = os.path.join(pkg_gazebo, 'worlds', 'turtlebot3_autorace_2020.world')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'world': world_file, 'verbose': 'true'}.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_config,
            'use_sim_time': True
        }]
    )

    microros_bridge = Node(
        package='yahboomcar_gazebo',
        executable='microros_sim_bridge.py',
        output='screen'
    )

    gimbal_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gimbal_position_controller', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'yahboomcar',
            '-x', '0.8',
            '-y', '-1.75',
            '-z', '0.05',
            '-Y', '0.0'
        ],
        output='screen'
    )

    return LaunchDescription([
        gazebo_models_path,
        gazebo,
        robot_state_publisher,
        microros_bridge,
        gimbal_controller_spawner,
        spawn_entity
    ])
