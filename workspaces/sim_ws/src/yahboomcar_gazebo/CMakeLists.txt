cmake_minimum_required(VERSION 3.8)
project(yahboomcar_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch urdf worlds rviz config models
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/microros_sim_bridge.py scripts/test_sim_topics.py scripts/collect_yolo_dataset.py scripts/auto_drive_record.py
           scripts/particle_filter_node.py scripts/mcl_core.py scripts/mcl_student.py scripts/plot_mcl_log.py
           scripts/lr5_core.py scripts/lr5_student.py scripts/check_student.py scripts/real_robot_bridge.py
           scripts/lane_follower_node.py scripts/show_yolo_labels.py scripts/drive_logger.py scripts/route_follower_node.py scripts/object_mapper_node.py scripts/plot_lr5.py
  DESTINATION lib/${PROJECT_NAME}
)


install(PROGRAMS
  scripts/vision_detector_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
