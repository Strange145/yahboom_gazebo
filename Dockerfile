FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# Установка пакетов ROS 2, Gazebo, ros2_control, XFCE4 и noVNC
RUN apt-get update && apt-get install -y \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control \
    ros-humble-ros2-controllers \
    ros-humble-xacro \
    ros-humble-tf-transformations \
    ros-humble-robot-localization \
    ros-humble-imu-complementary-filter \
    ros-humble-teleop-twist-keyboard \
    python3-pykdl \
    python3-pip \
    xvfb \
    x11vnc \
    xfce4 \
    xfce4-terminal \
    dbus-x11 \
    novnc \
    websockify \
    && rm -rf /var/lib/apt/lists/*

# Скрипт запуска рабочего стола XFCE4 и веб-доступа noVNC (порт 8080)
RUN printf '#!/bin/bash\nexport DISPLAY=:1\nXvfb :1 -screen 0 1600x900x24 &\nsleep 1\ndbus-launch --exit-with-session startxfce4 &\nx11vnc -display :1 -nopw -forever -shared -rfbport 5900 &\nwebsockify --web=/usr/share/novnc/ 8080 localhost:5900 &\nexec bash\n' > /start_vnc.sh && \
    chmod +x /start_vnc.sh

WORKDIR /ros2_ws

RUN pip install --no-cache-dir torch torchvision --index-url https://download.pytorch.org/whl/cpu && \
    pip install --no-cache-dir ultralytics "numpy<2"


# Автоматический source всех воркспейсов при открытии любого терминала
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "[ -f /ros2_ws/vendor_ws/install/setup.bash ] && source /ros2_ws/vendor_ws/install/setup.bash" >> ~/.bashrc && \
    echo "[ -f /ros2_ws/sim_ws/install/setup.bash ] && source /ros2_ws/sim_ws/install/setup.bash" >> ~/.bashrc
