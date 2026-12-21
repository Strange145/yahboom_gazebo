#!/bin/bash
# Запуск узлов ЛР3-ЛР5 на реальном роботе Yahboom MicroROS-Pi5.
# Выполняется в Docker-контейнере робота (ssh на робота, затем ./ros2_humble.sh), из папки архива.
# Перед этим на роботе запущены агент micro-ROS и bringup (см. методички, раздел «Реальный робот»).
#
#   bash robot.sh check                      проверить топики, TF и библиотеки
#   bash robot.sh camera                     TF камеры и /camera_info (если драйвер их не даёт)
#   bash robot.sh lr3 [параметры]            движение по разметке (детектор + координатор)
#   bash robot.sh lr3-log [секунды]          журнал заезда ЛР3
#   bash robot.sh lr4 [карта.yaml] [параметры]   фильтр частиц на карте
#   bash robot.sh lr5 "x1,y1 x2,y2 ..." [карта.yaml] [параметры]   маршрут и карта объектов
#   bash robot.sh stop                       остановить узлы и робота
#
# Параметры передаются как в ROS: -p имя:=значение, например  bash robot.sh lr4 map.yaml -p impl:=student
cd "$(dirname "$0")"
DIR=$(pwd)
S=$DIR/scripts
RES=$DIR/results
LOGS=$DIR/logs
mkdir -p "$RES" "$LOGS"
# Эталонная модель обучена на реальном полигоне. Быстрее на процессоре Pi - формат OpenVINO:
#   yolo export model=weights/best.pt format=openvino imgsz=320,  затем MODEL=weights/best_openvino_model bash robot.sh ...
MODEL=${MODEL:-$DIR/weights/best.pt}
DEFAULT_MAP=/root/yahboomcar_ws/src/yahboomcar_nav/maps/yahboom_map.yaml   # куда сохраняет карту курс Yahboom
COMMON="-p use_sim_time:=false"

run() {   # run имя скрипт параметры... - запуск узла в фоне с журналом
    local name=$1; shift
    python3 "$S/$1" --ros-args "${@:2}" > "$LOGS/$name.log" 2>&1 &
    echo $! >> "$LOGS/pids"
    echo "запущен $name (журнал logs/$name.log)"
}

wait_all() {
    echo "Ctrl+C - остановить"
    trap 'bash "$DIR/robot.sh" stop; exit 0' INT
    wait
}

case "$1" in
check)
    ok=1
    for m in numpy cv2 yaml PIL scipy matplotlib ultralytics; do
        python3 -c "import $m" 2>/dev/null && echo "  [OK]   python: $m" || { echo "  [НЕТ]  python: $m  (pip3 install $m)"; ok=0; }
    done
    topics=$(timeout 10 ros2 topic list 2>/dev/null)
    for t in /scan /odom_raw /imu /cmd_vel /image_raw /camera_info; do
        echo "$topics" | grep -qx "$t" && echo "  [OK]   топик $t" || { echo "  [НЕТ]  топик $t"; ok=0; }
    done
    for f in laser_frame camera_link; do
        timeout 5 ros2 run tf2_ros tf2_echo base_footprint $f 2>/dev/null | grep -q Translation \
            && echo "  [OK]   TF base_footprint -> $f" || { echo "  [НЕТ]  TF base_footprint -> $f"; ok=0; }
    done
    [ -e "$MODEL" ] && echo "  [OK]   модель $MODEL" || { echo "  [НЕТ]  модель $MODEL"; ok=0; }
    [ $ok = 1 ] && echo "Всё готово" || echo "Есть проблемы: см. [НЕТ] выше и раздел «Реальный робот» методички"
    ;;
camera)
    # Смещение камеры относительно base_link: измерьте на своём роботе и поправьте (м, рад)
    CX=${CAMERA_X:-0.04}; CZ=${CAMERA_Z:-0.19}; PITCH=${CAMERA_PITCH:-0.30}
    ros2 run tf2_ros static_transform_publisher --x "$CX" --z "$CZ" --pitch "$PITCH" \
        --frame-id base_link --child-frame-id camera_link > "$LOGS/camera_tf.log" 2>&1 &
    echo $! >> "$LOGS/pids"
    if ! timeout 5 ros2 topic list | grep -qx /camera_info; then
        run camera_info real_robot_bridge.py -p publish_camera_info:=true
    fi
    echo "TF base_link -> camera_link: x=$CX z=$CZ pitch=$PITCH"
    ;;
lr3)
    shift
    run detector vision_detector_node.py -p model_path:="$MODEL" -p publish_annotated:=false
    # Камера робота 640×480 против 320×240 в симуляции: пиксельные пороги ×2 по стороне, площади ×4
    run lane_follower lane_follower_node.py -p focal_px:=554.0 -p min_area:=240 -p max_area:=10000 \
        -p light_min_height:=28 "$@"
    wait_all
    ;;
lr3-log)
    python3 "$S/drive_logger.py" --ros-args -p duration:="${2:-120}.0" -p out:="$RES/drive"
    ;;
lr4)
    shift
    MAP=$DEFAULT_MAP; case "$1" in *.yaml) MAP=$1; shift ;; esac
    # Рама map из SLAM начинается в позе робота при построении карты: поставьте робота туда же
    run particle_filter particle_filter_node.py $COMMON -p map_yaml:="$MAP" \
        -p initial_x:=0.0 -p initial_y:=0.0 -p initial_yaw:=0.0 \
        -p odom_scale_trans:=1.0 -p odom_scale_rot:=1.0 -p csv_path:="$RES/mcl.csv" "$@"
    wait_all
    ;;
lr5)
    ROUTE=$2
    [ -z "$ROUTE" ] && { echo 'Укажите маршрут: bash robot.sh lr5 "x1,y1 x2,y2 ..." [карта.yaml]'; exit 1; }
    shift 2
    MAP=$DEFAULT_MAP; case "$1" in *.yaml) MAP=$1; shift ;; esac
    run particle_filter particle_filter_node.py $COMMON -p map_yaml:="$MAP" \
        -p initial_x:=0.0 -p initial_y:=0.0 -p initial_std_xy:=0.05 -p initial_std_yaw:=0.05 \
        -p odom_scale_trans:=1.0 -p odom_scale_rot:=1.0 -p csv_path:="$RES/mcl.csv" "$@"
    run detector vision_detector_node.py -p model_path:="$MODEL" -p publish_annotated:=false
    run route_follower route_follower_node.py $COMMON -p route:="$ROUTE" -p csv_path:="$RES/route.csv" "$@"
    run object_mapper object_mapper_node.py $COMMON -p use_ground_truth:=false -p csv_path:="$RES/objects.csv" "$@"
    wait_all
    ;;
stop)
    [ -f "$LOGS/pids" ] && { kill $(cat "$LOGS/pids") 2>/dev/null; rm -f "$LOGS/pids"; }
    ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" > /dev/null 2>&1
    echo "узлы остановлены, робот стоит"
    ;;
*)
    sed -n 2,15p "$0"
    ;;
esac
