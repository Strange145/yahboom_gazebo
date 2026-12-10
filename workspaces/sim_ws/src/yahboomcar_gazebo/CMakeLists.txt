cmake_minimum_required(VERSION 3.8)
project(yahboomcar_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch urdf worlds rviz config models
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/microros_sim_bridge.py scripts/test_sim_topics.py scripts/collect_yolo_dataset.py scripts/auto_drive_record.py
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
