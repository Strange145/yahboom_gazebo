# Профиль docker compose выбирается автоматически, но его можно задать явно:
#   make up PROFILE=amd64   - любой x86 ПК (Windows/Linux), noVNC, программный рендер
#   make up PROFILE=igpu    - Linux + встроенная графика Intel/AMD, окна на рабочем столе хоста
#   make up PROFILE=nvidia  - Linux + NVIDIA (nvidia-container-toolkit), окна на рабочем столе хоста
#   make up PROFILE=mac     - Apple Silicon, noVNC, программный рендер
UNAME_M := $(shell uname -m)
UNAME_S := $(shell uname -s)

ifeq ($(UNAME_M),arm64)
	DEFAULT_PROFILE = mac
else ifneq ($(shell grep -qi microsoft /proc/version 2>/dev/null && echo wsl),)
	DEFAULT_PROFILE = amd64
else ifneq ($(shell command -v nvidia-smi 2>/dev/null),)
	DEFAULT_PROFILE = nvidia
else ifeq ($(and $(filter Linux,$(UNAME_S)),$(wildcard /dev/dri),$(DISPLAY)),)
	DEFAULT_PROFILE = amd64
else
	DEFAULT_PROFILE = igpu
endif

PROFILE ?= $(DEFAULT_PROFILE)
CONTAINER = yahboom_humble_$(PROFILE)

# Базовая директория воркспейса (/ros2_ws или /home/user)
ENV_PATHS = BASE_DIR=$$([ -d /ros2_ws/sim_ws ] && echo /ros2_ws || echo /home/user); \
            SIM_WS=$$BASE_DIR/sim_ws

# Окружение ROS внутри контейнера и запуск команды в нём (-t только при наличии терминала)
TTY := $(shell [ -t 0 ] && echo -it || echo -i)
ROS_ENV = $(ENV_PATHS); source /opt/ros/humble/setup.bash && source $$SIM_WS/install/setup.bash
ROS_EXEC = docker exec $(TTY) $(CONTAINER) bash -c
SIM_LAUNCH = ros2 launch yahboomcar_gazebo yahboomcar_sim.launch.py
HOUSE_WORLD = world:=/opt/ros/humble/share/turtlebot3_gazebo/worlds/turtlebot3_house.world x_pose:=-2.0 y_pose:=-0.5 yaw:=0.0
COLCON_ARGS = --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

ROBOT_MODEL ?= detailed

.PHONY: up down image profile build builds run run-light run-headless run-headless-light run-house run-house-light \
        yolo yolo-fast view dataset dataset-check train rviz run-drive drive drive-log drive-view search search-plot check robot-pack slam map-save mcl mcl-plot teleop shell clean

# Запуск контейнера в фоне под нужную платформу
up:
	@echo "Профиль: $(PROFILE) (контейнер $(CONTAINER))"
	@mkdir -p workspaces/yolo_dataset
	@if [ "$(PROFILE)" = "igpu" ] || [ "$(PROFILE)" = "nvidia" ]; then \
		command -v xhost >/dev/null && xhost +local:root >/dev/null || \
		echo "Внимание: xhost не найден, окна Gazebo могут не открыться (sudo apt install x11-xserver-utils)"; \
	fi
	docker compose --profile $(PROFILE) up -d

# Пересборка образа (после изменения Dockerfile)
image:
	docker compose --profile $(PROFILE) build

# Остановка контейнера
down:
	docker compose --profile $(PROFILE) down

# Показать выбранный профиль
profile:
	@echo "$(PROFILE)"

# Сборка всех пакетов sim_ws: описание робота (yahboomcar_description) и симуляция (yahboomcar_gazebo)
build:
	$(ROS_EXEC) '$(ENV_PATHS); source /opt/ros/humble/setup.bash && cd $$SIM_WS && colcon build $(COLCON_ARGS)'

# Быстрая пересборка пакета yahboomcar_gazebo
builds:
	$(ROS_EXEC) '$(ENV_PATHS); source $$SIM_WS/install/setup.bash && cd $$SIM_WS && colcon build --packages-select yahboomcar_gazebo $(COLCON_ARGS)'

# Симуляция Smart City с окном Gazebo (ROBOT_MODEL=detailed|light)
run:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) robot_model:=$(ROBOT_MODEL)'

# То же с упрощённой моделью
run-light:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) robot_model:=light'

# Без окна Gazebo (быстрый режим для алгоритмов и датасета)
run-headless:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) gui:=false robot_model:=$(ROBOT_MODEL)'

run-headless-light:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) gui:=false robot_model:=light'

# Yahboom в сцене TurtleBot3 House
run-house:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) $(HOUSE_WORLD) robot_model:=$(ROBOT_MODEL)'

run-house-light:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) $(HOUSE_WORLD) robot_model:=light'

# Модель YOLO: best.pt - эталонная (Markup, sign, traffic light), yolo_sim.pt - дообученная в ЛР2
YOLO_MODEL ?= /ros2_ws/weights/best.pt

# Узел распознавания YOLO с визуализацией (/yolo/image_annotated и /yolo/detections)
yolo:
	docker exec $(TTY) -e TORCH_CPP_LOG_LEVEL=ERROR $(CONTAINER) bash -c '$(ROS_ENV) && ros2 run yahboomcar_gazebo vision_detector_node.py --ros-args -p model_path:=$(YOLO_MODEL)'

# YOLO без отрисовки рамок (экономия CPU, только /yolo/detections)
yolo-fast:
	docker exec $(TTY) -e TORCH_CPP_LOG_LEVEL=ERROR $(CONTAINER) bash -c '$(ROS_ENV) && ros2 run yahboomcar_gazebo vision_detector_node.py --ros-args -p model_path:=$(YOLO_MODEL) -p publish_annotated:=false'

# Просмотр изображений (по умолчанию - кадры YOLO с рамками)
VIEW_TOPIC ?= /yolo/image_annotated
view:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run rqt_image_view rqt_image_view $(VIEW_TOPIC)'

# ЛР2: автоматический сбор и разметка датасета в workspaces/yolo_dataset/sim
SAMPLES ?= 400
dataset:
	docker exec $(TTY) -e TORCH_CPP_LOG_LEVEL=ERROR $(CONTAINER) bash -c '$(ROS_ENV) && ros2 run yahboomcar_gazebo collect_yolo_dataset.py --ros-args -p num_samples:=$(SAMPLES)'

# ЛР2: картинка с рамками разметки для проверки (workspaces/yolo_dataset/labels_check.png)
dataset-check:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo show_yolo_labels.py /ros2_ws/yolo_dataset/sim /ros2_ws/yolo_dataset/labels_check.png'

# ЛР2: дообучение эталонной модели на датасете симулятора (TRAIN_ARGS="imgsz=640")
EPOCHS ?= 50
TRAIN_MODEL ?= /ros2_ws/weights/best.pt
TRAIN_ARGS ?=
train:
	docker exec $(TTY) -e TORCH_CPP_LOG_LEVEL=ERROR $(CONTAINER) bash -c 'cd /ros2_ws/yolo_dataset && yolo detect train model=$(TRAIN_MODEL) data=sim/data.yaml imgsz=320 epochs=$(EPOCHS) batch=16 workers=0 project=/ros2_ws/yolo_dataset/runs name=sim exist_ok=True $(TRAIN_ARGS) && cp runs/sim/weights/best.pt /ros2_ws/weights/yolo_sim.pt && echo "Модель сохранена: weights/yolo_sim.pt"'

# RViz2 для просмотра топиков и детекций
rviz:
	$(ROS_EXEC) '$(ROS_ENV) && rviz2'

# ЛР4, часть 1: построение карты SLAM Toolbox
slam:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true'

# ЛР4, часть 1: сохранение карты в workspaces/sim_ws/maps/$(MAP_NAME).pgm/.yaml
MAP_NAME ?= lr4_map
map-save:
	$(ROS_EXEC) '$(ROS_ENV) && mkdir -p $$SIM_WS/maps && ros2 run nav2_map_server map_saver_cli -t /map -f $$SIM_WS/maps/$(MAP_NAME) --ros-args -p save_map_timeout:=10.0'

# ЛР4, часть 2: фильтр частиц на сохранённой карте (параметры: MCL_ARGS="init_mode:=global num_particles:=2000")
MCL_ARGS ?=
mcl:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 launch yahboomcar_gazebo lr4_mcl.launch.py map:=$$SIM_WS/maps/$(MAP_NAME).yaml $(MCL_ARGS)'

# ЛР4: графики по журналу фильтра частиц
mcl-plot:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo plot_mcl_log.py $$SIM_WS/lr4_results/mcl.csv'

# ЛР3: старт в правой полосе перед знаком STOP
DRIVE_POSE = x_pose:=-1.4 y_pose:=-1.30 yaw:=0.0
run-drive:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) robot_model:=light $(DRIVE_POSE)'

# ЛР3: YOLO + движение по разметке с остановками (параметры: DRIVE_ARGS="kp:=1.5 speed:=0.15")
DRIVE_ARGS ?=
drive:
	docker exec $(TTY) -e TORCH_CPP_LOG_LEVEL=ERROR $(CONTAINER) bash -c '$(ROS_ENV) && ros2 launch yahboomcar_gazebo lr3_drive.launch.py $(DRIVE_ARGS)'

# ЛР3: журнал заезда (CSV + PNG в workspaces/sim_ws/lr3_results/)
DURATION ?= 120
drive-log:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo drive_logger.py --ros-args -p duration:=$(DURATION).0'

# ЛР5: локализация + YOLO + движение по маршруту + карта объектов
#   (параметры: SEARCH_ARGS="target:=pedestrian stop_on_target:=true lookahead:=0.5")
SEARCH_ARGS ?=
search:
	docker exec $(TTY) -e TORCH_CPP_LOG_LEVEL=ERROR $(CONTAINER) bash -c '$(ROS_ENV) && ros2 launch yahboomcar_gazebo lr5_search.launch.py map:=$$SIM_WS/maps/$(MAP_NAME).yaml $(SEARCH_ARGS)'

# ЛР5: рисунок и показатели (workspaces/sim_ws/lr5_results/lr5.png)
search-plot:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo plot_lr5.py $$SIM_WS/lr5_results $$SIM_WS/maps/$(MAP_NAME).yaml'

# Архив для реального робота MicroROS-Pi5: скрипты узлов, веса и robot.sh (запуск в контейнере робота)
ROBOT_SCRIPTS = vision_detector_node.py lane_follower_node.py drive_logger.py particle_filter_node.py \
                mcl_core.py mcl_student.py route_follower_node.py object_mapper_node.py lr5_core.py lr5_student.py \
                check_student.py real_robot_bridge.py plot_mcl_log.py plot_lr5.py
robot-pack:
	@rm -rf build_robot && mkdir -p build_robot/robot_labs/scripts build_robot/robot_labs/weights
	@cp workspaces/robot/robot.sh build_robot/robot_labs/
	@cd workspaces/sim_ws/src/yahboomcar_gazebo/scripts && cp $(ROBOT_SCRIPTS) ../../../../../build_robot/robot_labs/scripts/
	@cp weights/best.pt build_robot/robot_labs/weights/
	@COPYFILE_DISABLE=1 tar --no-xattrs -czf robot_labs.tar.gz -C build_robot robot_labs && rm -rf build_robot
	@echo "Готово: robot_labs.tar.gz. Скопируйте на робота: scp robot_labs.tar.gz pi@<IP робота>:~/"

# Автотест заготовок студента: make check LAB=lr4 (mcl_student.py) или LAB=lr5 (lr5_student.py)
LAB ?= lr4
check:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo check_student.py $(LAB) $(CHECK_ARGS)'

# Окно отладки координатора (рамки, зона интереса, ошибка)
drive-view:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run rqt_image_view rqt_image_view /lane/debug_image'

# Клавиатурное управление роботом
teleop:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run teleop_twist_keyboard teleop_twist_keyboard'

# Вход в терминал контейнера
shell:
	docker exec $(TTY) $(CONTAINER) bash

# Удаление временных .bak файлов
clean:
	find . \( -name "*.bak" -o -name "*.camera_bak" \) -delete
