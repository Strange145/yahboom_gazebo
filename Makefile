# Автоматическое определение архитектуры (arm64 -> mac, x86_64 -> linux/amd64)
UNAME_M := $(shell uname -m)
ifeq ($(UNAME_M),arm64)
	PROFILE = mac
	CONTAINER = yahboom_humble_mac
else
	PROFILE = amd64
	CONTAINER = yahboom_humble_amd64
endif

.PHONY: up down build sim sim-headless shell clean

# Запуск контейнера в фоне под нужную платформу
up:
	docker compose --profile $(PROFILE) up -d

# Остановка контейнера
down:
	docker compose --profile $(PROFILE) down

# Пересборка ROS 2 рабочего пространства внутри контейнера
builds:
	docker exec -it $(CONTAINER) bash -c "mkdir -p /home/user/sim_ws/src/yahboomcar_gazebo/rviz && source /home/user/vendor_ws/install/setup.bash && cd /home/user/sim_ws && colcon build --symlink-install --packages-select yahboomcar_gazebo --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3"

# Запуск симуляции с графическим окном Gazebo
sim:
	docker exec -it $(CONTAINER) bash -c "source /ros2_ws/sim_ws/install/setup.bash && ros2 launch yahboomcar_gazebo yahboomcar_sim.launch.py"

# Запуск симуляции без окна Gazebo (быстрый режим для алгоритмов)
sim-headless:
	docker exec -it $(CONTAINER) bash -c "source /ros2_ws/sim_ws/install/setup.bash && ros2 launch yahboomcar_gazebo yahboomcar_sim.launch.py gui:=false"

# Вход в терминал контейнера
shell:
	docker exec -it $(CONTAINER) bash

# Удаление временных .bak файлов
clean:
	find . -name "*.bak" -o -name "*.camera_bak" -delete
