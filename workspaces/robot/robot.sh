#!/bin/bash
# Запуск узлов студента на роботе Yahboom MicroROS-Pi5 (внутри Docker-контейнера робота)
#   bash robot.sh check                          топики, TF, библиотеки
#   bash robot.sh camera                         драйвер камеры, /camera_info, TF камеры и лидара
#   bash robot.sh node <модуль> [параметры]      узел из пакета студента, например  node lane_follower -p kp:=2.0
#   bash robot.sh drive-log [секунды]            журнал заезда ЛР3
#   bash robot.sh lr4-tools [карта.yaml]         карта /map и журнал локализации (/odom_noisy = /odom_raw)
#   bash robot.sh lr5-tools [карта.yaml]         то же + журналы маршрута и карты объектов
#   bash robot.sh stop                           остановить всё и робота
#
# Модуль - имя файла узла без .py. Параметры передаются как в ROS: -p имя:=значение
cd "$(dirname "$0")"
DIR=$(pwd)
S=$DIR/scripts
RES=$DIR/results
LOGS=$DIR/logs
PKG=$(cat "$DIR/package_name")
export PYTHONPATH="$DIR:$PYTHONPATH"
mkdir -p "$RES" "$LOGS"
DEFAULT_MAP=/root/yahboomcar_ws/src/yahboomcar_nav/maps/yahboom_map.yaml   # куда сохраняет карту курс Yahboom

has_publisher() {   # есть ли у топика издатель; без фоновой службы ros2, она может отдавать старые данные
    timeout 10 ros2 topic info "$1" --no-daemon --spin-time 3 2>/dev/null | grep -q "Publisher count: [1-9]"
}

bg() {   # bg имя программа параметры... - программа в фоне с журналом
    local name=$1; shift
    "$@" > "$LOGS/$name.log" 2>&1 &
    echo $! >> "$LOGS/pids"
    echo "запущен $name (журнал logs/$name.log)"
}

static_tf() {   # static_tf имя параметры... - напрямую, без ros2 run: иначе stop не завершит узел
    local name=$1; shift
    bg "$name" "$(ros2 pkg prefix tf2_ros)/lib/tf2_ros/static_transform_publisher" "$@"
}

run() {   # run имя скрипт параметры... - служебный узел в фоне с журналом
    local name=$1; shift
    bg "$name" python3 "$S/$1" --ros-args "${@:2}"
}

tools() {   # карта и журнал локализации
    run map map_publisher.py -p map_yaml:="$1"
    run mcl_monitor mcl_monitor.py -p odom_scale_trans:=1.0 -p odom_scale_rot:=1.0 -p csv_path:="$RES/mcl.csv"
}

case "$1" in
check)
    ok=1
    for m in numpy cv2 yaml PIL scipy matplotlib ultralytics openvino; do
        python3 -c "import $m" 2>/dev/null && echo "  [OK]   python: $m" || { echo "  [НЕТ]  python: $m  (pip3 install $m)"; ok=0; }
    done
    for f in laser_frame camera_link; do
        timeout 5 ros2 run tf2_ros tf2_echo base_footprint $f 2>/dev/null | grep -q Translation \
            && echo "  [OK]   TF base_footprint -> $f" || { echo "  [НЕТ]  TF base_footprint -> $f"; ok=0; }
    done
    python3 "$S/check_sensors.py" || ok=0
    [ $ok = 1 ] && echo "Всё готово" || echo "Есть проблемы: см. [НЕТ] выше и методичку «Запуск реального робота»"
    ;;
camera)
    # Смещение камеры относительно base_link: измерьте на своём роботе и поправьте (м, рад)
    CX=${CAMERA_X:-0.04}; CZ=${CAMERA_Z:-0.19}; PITCH=${CAMERA_PITCH:-0.30}
    static_tf camera_tf --x "$CX" --z "$CZ" --pitch "$PITCH" --frame-id base_link --child-frame-id camera_link
    # Рамы laser_frame в bringup нет, её публикуют только launch-файлы карты. Смещение - из yahboomcar_nav
    static_tf laser_tf --x -0.0046412 --z 0.094079 --frame-id base_link --child-frame-id laser_frame
    if ! has_publisher /image_raw; then
        # Камера не откалибрована, и /camera_info драйвера пустой: уводим его в другой топик
        bg camera "$(ros2 pkg prefix usb_cam)/lib/usb_cam/usb_cam_node_exe" --ros-args \
            -p video_device:="${CAMERA_DEV:-/dev/video0}" -p image_width:=640 -p image_height:=480 \
            -p framerate:=30.0 -p pixel_format:=mjpeg2rgb -r camera_info:=/camera_info_driver
        run camera_info real_robot_bridge.py -p publish_camera_info:=true
    fi
    echo "TF base_link -> camera_link: x=$CX z=$CZ pitch=$PITCH"
    ;;
node)
    [ -f "$DIR/$PKG/$2.py" ] || { echo "Нет узла $PKG/$2.py. Есть:"; ls "$DIR/$PKG" | grep '\.py$'; exit 1; }
    python3 -c "import sys; from importlib import import_module; import_module('$PKG.$2').main()" --ros-args "${@:3}"
    ;;
drive-log)
    python3 "$S/drive_logger.py" --ros-args -p duration:="${2:-120}.0" -p out:="$RES/drive"
    ;;
lr4-tools)
    tools "${2:-$DEFAULT_MAP}"
    ;;
lr5-tools)
    tools "${2:-$DEFAULT_MAP}"
    run search_monitor search_monitor.py -p out_dir:="$RES" -p use_ground_truth:=false
    ;;
stop)
    [ -f "$LOGS/pids" ] && { kill $(cat "$LOGS/pids") 2>/dev/null; rm -f "$LOGS/pids"; }
    ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" > /dev/null 2>&1
    echo "узлы остановлены, робот стоит"
    ;;
*)
    sed -n 2,11p "$0"
    ;;
esac
