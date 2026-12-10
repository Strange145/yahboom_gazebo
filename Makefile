# Автоматическое определение архитектуры (arm64 -> mac, x86_64 -> linux/amd64)
UNAME_M := $(shell uname -m)
ifeq ($(UNAME_M),arm64)
	PROFILE = mac
	CONTAINER = yahboom_humble_mac
else
	PROFILE = amd64
	CONTAINER = yahboom_humble_amd64
endif

# Универсальное определение базовой директории воркспейсов (/ros2_ws или /home/user)
ENV_PATHS = BASE_DIR=$$([ -d /ros2_ws/vendor_ws ] && echo /ros2_ws || echo /home/user); \
            VENDOR_SETUP=$$BASE_DIR/vendor_ws/install/setup.bash; \
            SIM_WS=$$BASE_DIR/sim_ws

.PHONY: up down build builds sim sim-headless shell clean

# Запуск контейнера в фоне под нужную платформу
up:
	docker compose --profile $(PROFILE) up -d

# Остановка контейнера
down:
	docker compose --profile $(PROFILE) down

# Полная сборка sim_ws
build:
	docker exec -it $(CONTAINER) bash -c '$(ENV_PATHS); mkdir -p $$SIM_WS/src/yahboomcar_gazebo/rviz && source $$VENDOR_SETUP && cd $$SIM_WS && colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3'

# Быстрая пересборка пакета yahboomcar_gazebo
builds:
	docker exec -it $(CONTAINER) bash -c '$(ENV_PATHS); mkdir -p $$SIM_WS/src/yahboomcar_gazebo/rviz && source $$VENDOR_SETUP && cd $$SIM_WS && colcon build --symlink-install --packages-select yahboomcar_gazebo --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3'

# Запуск симуляции с графическим окном Gazebo
sim:
	docker exec -it $(CONTAINER) bash -c '$(ENV_PATHS); source $$VENDOR_SETUP && source $$SIM_WS/install/setup.bash && ros2 launch yahboomcar_gazebo yahboomcar_sim.launch.py'

# Запуск симуляции без окна Gazebo (быстрый режим для алгоритмов)
sim-headless:
	docker exec -it $(CONTAINER) bash -c '$(ENV_PATHS); source $$VENDOR_SETUP && source $$SIM_WS/install/setup.bash && ros2 launch yahboomcar_gazebo yahboomcar_sim.launch.py gui:=false'

# Запуск узла распознавания YOLO с визуализацией (/yolo/image_annotated и /yolo/detections)
yolo:
	docker exec -it -e TORCH_CPP_LOG_LEVEL=ERROR $(CONTAINER) bash -c '$(ENV_PATHS); source $$VENDOR_SETUP && source $$SIM_WS/install/setup.bash && ros2 run yahboomcar_gazebo vision_detector_node.py'

# Запуск узла YOLO без отрисовки рамок (экономия CPU, только /yolo/detections)
yolo-fast:
	docker exec -it -e TORCH_CPP_LOG_LEVEL=ERROR $(CONTAINER) bash -c '$(ENV_PATHS); source $$VENDOR_SETUP && source $$SIM_WS/install/setup.bash && ros2 run yahboomcar_gazebo vision_detector_node.py --ros-args -p publish_annotated:=false'

# Запуск RViz2 для просмотра топиков и детекций
rviz:
	docker exec -it $(CONTAINER) bash -c '$(ENV_PATHS); source $$VENDOR_SETUP && source $$SIM_WS/install/setup.bash && rviz2'


# Вход в терминал контейнера
shell:
	docker exec -it $(CONTAINER) bash

# Удаление временных .bak файлов
clean:
	find . -name "*.bak" -o -name "*.camera_bak" -delete
