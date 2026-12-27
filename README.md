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

Образ Docker занимает около 9 ГБ. При пересборке старый и новый образы хранятся одновременно, и если места не хватает, сборка завершается ошибкой `no space left on device`. На Mac задайте Docker Desktop не меньше 64 ГБ: Settings → Resources → Disk usage limit. На Windows с WSL2 такой настройки нет, нужно свободное место на диске компьютера. Кэш сборки очищает `docker builder prune -a`.

После обновления репозитория, если изменился `Dockerfile`, образ нужно пересобрать: `make down`, `make image`, `make up`. Команда `make up` сама старый образ не обновляет. Признак старого образа - ошибка `No module named 'openvino'` в ЛР2.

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

## Лабораторные работы

Готовых решений в репозитории нет: узлы ЛР2-ЛР5 студент пишет сам в своём пакете `workspaces/sim_ws/src/yahboom_basics`. Для ЛР3-ЛР5 в `workspaces/sim_ws/templates` лежат заготовки: подписки, публикации и параметры готовы, функции алгоритма пустые. Здесь лежат симулятор, сборщик кадров, модуль чтения карты и поля расстояний (`yahboomcar_tools.grid_map`), а также узлы-наблюдатели, которые измеряют качество движения, локализации и карты объектов.

## Реальный робот

`make robot-pack` собирает архив `robot_labs.tar.gz`: пакет студента, веса YOLO и скрипт `robot.sh`. Архив копируется на робота Yahboom MicroROS-Pi5 и запускается в его Docker-контейнере, пакет собирать не нужно. Имена и типы основных топиков у робота те же, что в симуляции. Порядок действий описан в инструкции «Запуск реального робота», список команд показывает `bash robot.sh`.

## Полезные команды
* `make shell` - открыть терминал внутри контейнера.
* `make down` - остановить и удалить контейнер.
* `make image` - пересобрать образ после изменения `Dockerfile`.
* `make builds` - быстро пересобрать только пакет `yahboomcar_gazebo`.
* `make rviz` - открыть RViz2.
* `make view` - просмотр изображений (`VIEW_TOPIC=/image_raw`).
* `make dataset`, `make dataset-check` - ЛР2: сбор кадров, просмотр разметки.
* `make run-drive`, `make drive-log` - ЛР3: старт перед знаком STOP, журнал заезда.
* `make slam`, `make map-save`, `make lr4-tools`, `make mcl-plot`, `make teleop` - ЛР4: карта, инструменты для фильтра частиц, графики.
* `make lr5-tools`, `make search-plot` - ЛР5: журналы маршрута и объектов, рисунок.
* `make robot-pack` - архив с узлами студента для реального робота.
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

## Лицензия

Код проекта распространяется по лицензии [MIT](LICENSE). Она не распространяется на чужие материалы:

| Файлы | Чьи | Лицензия |
|---|---|---|
| `workspaces/sim_ws/src/yahboomcar_description` (модель робота: URDF и меши) | [Yahboom](https://github.com/YahboomTechnology/MicroROS-Car-Pi5) | производителем не указана, права принадлежат Yahboom |
| `yahboomcar_description/test/*.py` (шаблоны ROS 2) | Open Source Robotics Foundation | Apache 2.0 |
| веса YOLO: `weights/*.pt`, `yahboomcar_gazebo/weights/best.pt` | обучены в этом проекте с помощью [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics) | AGPL-3.0 |
