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
# Без адреса D-Bus окна Qt (Gazebo, RViz2, rqt) в docker exec зависают при запуске, поэтому шина отключена
DOCKER_EXEC = docker exec $(TTY) -e DBUS_SESSION_BUS_ADDRESS=disabled: $(CONTAINER)
ROS_EXEC = $(DOCKER_EXEC) bash -c
# Закрытое окно терминала не останавливает симуляцию в контейнере, и два запуска одновременно управляют
# светофорами. Поэтому перед стартом прошлая симуляция завершается.
SIM_PROC = "bin/[r]os2 launch yahboomcar_gazebo yahboomcar_sim"
SIM_STOP = pkill -INT -f $(SIM_PROC); \
           for i in 1 2 3 4 5 6 7 8 9 10; do pgrep -f $(SIM_PROC) >/dev/null || break; sleep 1; done; \
           pkill -9 -f $(SIM_PROC); pkill -9 -x gzserver; pkill -9 -x gzclient; \
           pkill -9 -f "[r]obot_state_publisher/robot_state_publisher"; \
           pkill -9 -f "lib/yahboomcar_gazebo/[m]icroros_sim_bridge"
SIM_LAUNCH = { $(SIM_STOP); ros2 launch yahboomcar_gazebo yahboomcar_sim.launch.py
HOUSE_WORLD = world:=/opt/ros/humble/share/turtlebot3_gazebo/worlds/turtlebot3_house.world x_pose:=-2.0 y_pose:=-0.5 yaw:=0.0
COLCON_ARGS = --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

ROBOT_MODEL ?= detailed

.PHONY: up down image profile build builds run run-light run-headless run-headless-light run-house run-house-light \
        view dataset dataset-check rviz run-drive drive-log slam map-save lr4-tools mcl-plot lr5-tools search-plot \
        robot-pack teleop shell clean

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
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) robot_model:=$(ROBOT_MODEL); }'

# То же с упрощённой моделью
run-light:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) robot_model:=light; }'

# Без окна Gazebo (быстрый режим для алгоритмов и датасета)
run-headless:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) gui:=false robot_model:=$(ROBOT_MODEL); }'

run-headless-light:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) gui:=false robot_model:=light; }'

# Yahboom в сцене TurtleBot3 House
run-house:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) $(HOUSE_WORLD) robot_model:=$(ROBOT_MODEL); }'

run-house-light:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) $(HOUSE_WORLD) robot_model:=light; }'

# Просмотр изображений (по умолчанию - кадры с рамками от узла детектора)
VIEW_TOPIC ?= /yolo/image_annotated
view:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run rqt_image_view rqt_image_view $(VIEW_TOPIC)'

# ЛР2: сбор кадров и описаний сцены в workspaces/yolo_dataset/raw (рамки вычисляет скрипт студента)
SAMPLES ?= 400
dataset:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo collect_frames.py --ros-args -p num_samples:=$(SAMPLES)'

# ЛР2: картинка с рамками разметки для проверки (workspaces/yolo_dataset/labels_check.png)
dataset-check:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo show_yolo_labels.py /ros2_ws/yolo_dataset/sim /ros2_ws/yolo_dataset/labels_check.png'

# RViz2 для просмотра топиков и детекций
rviz:
	$(ROS_EXEC) '$(ROS_ENV) && rviz2 --ros-args -p use_sim_time:=true'

# ЛР4, часть 1: построение карты SLAM Toolbox
slam:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true'

# ЛР4, часть 1: сохранение карты в workspaces/sim_ws/maps/$(MAP_NAME).pgm/.yaml
MAP_NAME ?= lr4_map
map-save:
	$(ROS_EXEC) '$(ROS_ENV) && mkdir -p $$SIM_WS/maps && ros2 run nav2_map_server map_saver_cli -t /map -f $$SIM_WS/maps/$(MAP_NAME) --ros-args -p save_map_timeout:=10.0'

# ЛР4, часть 2: карта, одометрия с ошибкой, журнал и RViz2 (TOOLS_ARGS="odom_scale_rot:=1.3"); сам фильтр пишет студент
TOOLS_ARGS ?=
lr4-tools:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 launch yahboomcar_gazebo lr4_tools.launch.py map:=$$SIM_WS/maps/$(MAP_NAME).yaml $(TOOLS_ARGS)'

# ЛР4: графики по журналу фильтра частиц
mcl-plot:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo plot_mcl_log.py $$SIM_WS/lr4_results/mcl.csv'

# ЛР3: старт в правой полосе перед знаком STOP
DRIVE_POSE = x_pose:=-0.95 y_pose:=-1.22 yaw:=0.0
run-drive:
	$(ROS_EXEC) '$(ROS_ENV) && $(SIM_LAUNCH) robot_model:=light $(DRIVE_POSE); }'

# ЛР3: журнал заезда (CSV + PNG в workspaces/sim_ws/lr3_results/)
DURATION ?= 120
drive-log:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo drive_logger.py --ros-args -p duration:=$(DURATION).0'

# ЛР5: карта, журналы маршрута и объектов, RViz2; узлы запускает студент своим launch-файлом
lr5-tools:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 launch yahboomcar_gazebo lr5_tools.launch.py map:=$$SIM_WS/maps/$(MAP_NAME).yaml $(TOOLS_ARGS)'

# ЛР5: рисунок и показатели (workspaces/sim_ws/lr5_results/lr5.png)
search-plot:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run yahboomcar_gazebo plot_lr5.py $$SIM_WS/lr5_results $$SIM_WS/maps/$(MAP_NAME).yaml'

# Архив для реального робота MicroROS-Pi5: пакет студента, веса и robot.sh (запуск в контейнере робота)
STUDENT_PKG ?= yahboom_basics
PKG_DIR = workspaces/sim_ws/src
robot-pack:
	@test -d $(PKG_DIR)/$(STUDENT_PKG)/$(STUDENT_PKG) || { \
		echo "Нет пакета $(PKG_DIR)/$(STUDENT_PKG): его создают в ЛР1. Другой пакет: make robot-pack STUDENT_PKG=имя"; \
		echo "Пакеты с узлами в $(PKG_DIR):"; \
		for d in $(PKG_DIR)/*; do n=$$(basename "$$d"); \
			case "$$n" in yahboomcar_*) ;; *) if [ -d "$$d/$$n" ]; then echo "  $$n"; fi ;; esac; done; \
		exit 1; }
	@rm -rf build_robot && mkdir -p build_robot/robot_labs/scripts
	@cp workspaces/robot/robot.sh build_robot/robot_labs/
	@cp -R $(PKG_DIR)/$(STUDENT_PKG)/$(STUDENT_PKG) $(PKG_DIR)/yahboomcar_gazebo/yahboomcar_tools weights build_robot/robot_labs/
	@cd $(PKG_DIR)/yahboomcar_gazebo/scripts && cp drive_logger.py map_publisher.py mcl_monitor.py search_monitor.py plot_mcl_log.py plot_lr5.py real_robot_bridge.py check_sensors.py $(CURDIR)/build_robot/robot_labs/scripts/
	@echo $(STUDENT_PKG) > build_robot/robot_labs/package_name
	@find build_robot -name __pycache__ -prune -exec rm -rf {} +
	@COPYFILE_DISABLE=1 tar --no-xattrs -czf robot_labs.tar.gz -C build_robot robot_labs && rm -rf build_robot
	@echo "Готово: robot_labs.tar.gz. Скопируйте на робота: scp robot_labs.tar.gz pi@<IP робота>:~/"

# Клавиатурное управление роботом
teleop:
	$(ROS_EXEC) '$(ROS_ENV) && ros2 run teleop_twist_keyboard teleop_twist_keyboard'

# Вход в терминал контейнера
shell:
	$(DOCKER_EXEC) bash

# Удаление временных .bak файлов
clean:
	find . \( -name "*.bak" -o -name "*.camera_bak" \) -delete
