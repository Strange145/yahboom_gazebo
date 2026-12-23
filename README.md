# Yahboomcar ROS 2 Humble Simulation (Smart City)

Симуляция робота Yahboomcar в Gazebo Classic (ROS 2 Humble, Docker) для лабораторных работ по интеллектуальной робототехнике. Работает на Mac с Apple Silicon и на ПК: со встроенной графикой, с видеокартой NVIDIA или без ускорения. Методички к лабораторным работам выдаёт преподаватель.

## Быстрый старт

1. Запуск контейнера (профиль выбирается автоматически, см. ниже):
   ```bash
   make up
   ```

2. Сборка пакетов ROS 2 (при первом запуске и после изменения кода):
   ```bash
   make build
   ```

3. Запуск симуляции Smart City:
   * С графическим окном Gazebo:
     ```bash
     make run
     ```
   * Без окна Gazebo (быстрее, например для сбора датасета):
     ```bash
     make run-headless
     ```

## Платформы и профили Docker

`make up` сам выбирает профиль; посмотреть выбор - `make profile`, задать вручную - `make up PROFILE=<имя>` (тот же `PROFILE=` нужен и остальным командам, если он отличается от автоматического).

| Профиль | Когда выбирается | Где окна Gazebo | Рендер |
|---|---|---|---|
| `mac` | Apple Silicon | браузер, <http://localhost:8080/vnc.html> | программный |
| `nvidia` | x86 + есть `nvidia-smi` | рабочий стол Linux | GPU NVIDIA, YOLO на CUDA |
| `igpu` | x86 Linux + `/dev/dri` + запущенный X/Wayland | рабочий стол Linux | встроенная Intel/AMD (Mesa) |
| `amd64` | Windows (WSL2) и всё остальное, например ВМ | браузер, <http://localhost:8080/vnc.html> | программный |

Для `nvidia` на хосте нужны драйвер NVIDIA и [nvidia-container-toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html). Для `igpu` и `nvidia` `make up` выполняет `xhost +local:root`, чтобы контейнер мог открыть окна на рабочем столе. Если GPU-профиль не заработал, запасной вариант - `make up PROFILE=amd64`.

На Windows нужны Docker Desktop с бэкендом WSL2 и Ubuntu в WSL2 (`wsl --install -d Ubuntu`). В настройках Docker Desktop включите Resources → WSL integration для Ubuntu. Клонируйте репозиторий и запускайте `make` из терминала Ubuntu, в домашней папке WSL (`~/`), а не на диске `C:`: так файлы не получат переводы строк Windows и не будут медленно читаться контейнером. `make` ставится командой `sudo apt install make`. Окна открываются в браузере Windows по адресу <http://localhost:8080/vnc.html>.

Проверить, что рендер идёт на GPU (внутри `make shell`): `glxinfo -B | grep renderer` - не должно быть `llvmpipe`.

## Реальный робот

Узлы ЛР3–ЛР5 работают и на роботе Yahboom MicroROS-Pi5: топики у него те же, что в симуляции. `make robot-pack` собирает архив `robot_labs.tar.gz` со скриптами узлов, весами YOLO и скриптом `robot.sh`. Архив копируется на робота и запускается в его Docker-контейнере, пакет собирать не нужно. Порядок действий описан в ЛР3 (п. 4.7), ЛР4 (п. 4.9) и ЛР5 (п. 4.8).

## Полезные команды
* `make shell` - открыть терминал внутри контейнера.
* `make down` - остановить и удалить контейнер.
* `make image` - пересобрать образ после изменения `Dockerfile`.
* `make yolo`, `make yolo-fast`, `make view` - детектор YOLO и просмотр изображений (`YOLO_MODEL=...`, `VIEW_TOPIC=...`).
* `make dataset`, `make dataset-check`, `make train` - команды ЛР2 (сбор и разметка датасета, дообучение YOLO).
* `make run-drive`, `make drive`, `make drive-view`, `make drive-log` - команды ЛР3 (движение по разметке и знакам).
* `make slam`, `make map-save`, `make mcl`, `make mcl-plot`, `make teleop` - команды ЛР4 (карта и фильтр частиц).
* `make search`, `make search-plot` - команды ЛР5 (движение по маршруту на карте и поиск объектов).
* `make check LAB=lr4`, `make check LAB=lr5` - автотест функций, которые студент пишет в ЛР4 и ЛР5.
* `make robot-pack` - архив для запуска узлов ЛР3–ЛР5 на реальном роботе.
* `make clean` - удалить временные резервные копии `.bak`.

## Выбор модели Yahboom

По умолчанию используется детализированная модель `detailed`, сохранённая в `urdf/yahboomcar_sim.urdf.xacro`.

Для учебных работ доступна упрощённая модель `light` с коробчатым корпусом, лидаром, IMU и неподвижной камерой на стойке (без подвеса):

```bash
make run-light
make run-headless-light
make run-house-light
```

Можно выбрать модель переменной при обычном запуске:

```bash
make run ROBOT_MODEL=light
make run-headless ROBOT_MODEL=detailed
make run-house ROBOT_MODEL=light
```

Light-модель находится в `workspaces/sim_ws/src/yahboomcar_gazebo/urdf/yahboomcar_light.urdf.xacro` и нагружает компьютер заметно меньше. Камера light-модели (320×240, 15 кадров/с) публикует те же `/image_raw` и `/camera_info`, что и detailed-модель; подвес с сервоприводами есть только в detailed-модели.
