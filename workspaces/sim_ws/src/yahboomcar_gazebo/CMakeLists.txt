cmake_minimum_required(VERSION 3.8)
project(yahboomcar_gazebo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Модуль для узлов студента: from yahboomcar_tools.grid_map import GridMap
ament_python_install_package(yahboomcar_tools)

install(
  DIRECTORY launch urdf worlds rviz config models
  DESTINATION share/${PROJECT_NAME}
)

file(GLOB NODE_SCRIPTS CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} scripts/*.py)
install(
  PROGRAMS ${NODE_SCRIPTS}
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
