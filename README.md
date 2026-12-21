# Yahboomcar ROS 2 Humble Simulation (Smart City)

Оптимизированная сборка симуляции Yahboomcar в Gazebo Classic для работы на **Apple Silicon (M1–M4 / `arm64`)** и **ПК (`x86_64`)** без дискретной видеокарты.

## Быстрый старт

1. **Запуск контейнера** (сам определит Mac `arm64` или ПК `x86_64`):
   ```bash
   make up
   ```

2. **Сборка ROS 2 пакетов** (при первом запуске или изменении кода):
   ```bash
   make build
   ```

3. **Запуск симуляции Smart City:**
   * С графическим окном Gazebo:
     ```bash
     make run
     ```
   * В фоновом режиме без GUI (для нейросетей и записи датасета):
     ```bash
     make run-headless
     ```

## Платформы и профили Docker

`make up` сам выбирает профиль; посмотреть выбор — `make profile`, задать вручную — `make up PROFILE=<имя>` (тот же `PROFILE=` нужен и остальным командам, если он отличается от автоматического).

| Профиль | Когда выбирается | Где окна Gazebo | Рендер |
|---|---|---|---|
| `mac` | Apple Silicon | браузер, <http://localhost:8080/vnc.html> | программный |
| `nvidia` | x86 + есть `nvidia-smi` | рабочий стол Linux | GPU NVIDIA, YOLO на CUDA |
| `igpu` | x86 Linux + `/dev/dri` + запущенный X/Wayland | рабочий стол Linux | встроенная Intel/AMD (Mesa) |
| `amd64` | всё остальное (Windows, ВМ) | браузер, <http://localhost:8080/vnc.html> | программный |

Для `nvidia` на хосте нужны драйвер NVIDIA и [nvidia-container-toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html). Для `igpu` и `nvidia` `make up` выполняет `xhost +local:root`, чтобы контейнер мог открыть окна на рабочем столе. Если GPU-профиль не заработал, запасной вариант — `make up PROFILE=amd64`.

Проверить, что рендер идёт на GPU (внутри `make shell`): `glxinfo -B | grep renderer` — не должно быть `llvmpipe`.

## Полезные команды
* `make shell` — открыть терминал внутри контейнера.
* `make down` — остановить и удалить контейнер.
* `make image` — пересобрать образ после изменения `Dockerfile`.
* `make yolo`, `make yolo-fast`, `make view` — детектор YOLO и просмотр изображений (`YOLO_MODEL=...`, `VIEW_TOPIC=...`).
* `make dataset`, `make dataset-check`, `make train` — команды ЛР2 (сбор и разметка датасета, дообучение YOLO).
* `make run-drive`, `make drive`, `make drive-view`, `make drive-log` — команды ЛР3 (движение по разметке и знакам).
* `make slam`, `make map-save`, `make mcl`, `make mcl-plot`, `make teleop` — команды ЛР4 (карта и фильтр частиц).
* `make clean` — удалить временные резервные копии `.bak`.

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

Light-модель находится в `workspaces/sim_ws/src/yahboomcar_gazebo/urdf/yahboomcar_light.urdf.xacro` и специально предназначена для снижения нагрузки в Gazebo. Камера light-модели (320×240, 15 кадров/с) публикует те же `/image_raw` и `/camera_info`, что и detailed-модель; подвес с сервоприводами есть только в detailed-модели.
