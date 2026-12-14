# Сборка и запуск

Пути в коде рассчитаны на папку `~/kuka_ws`.

## Установка

Нужны Ubuntu 24.04, ROS 2 Jazzy, MoveIt 2.

```bash
mkdir -p ~/kuka_ws && cp -r src ~/kuka_ws/
cd ~/kuka_ws && source /opt/ros/jazzy/setup.bash
colcon build
```

Используются отдельные окружения Python:

| Окружение | Для чего | Главные пакеты |
|---|---|---|
| `~/kuka_venv` | `detect_node` | ultralytics |
| `~/kuka_ws/voice_venv` | голос | vosk, sounddevice |
| `~/yolo-env` | съёмка и обучение | ultralytics, torch с CUDA (cu126 для GTX 1070) |

После любой правки в `src/` снова выполните `colcon build` и перезапустите изменённую ноду.

## Запуск

На пульте должна работать программа `ros_eki`. Каждая команда запускается в своём терминале, по порядку. В каждом терминале сначала:

```bash
source ~/kuka_ws/install/setup.bash
```

**1. MoveIt.** Дождитесь `You can start planning now!`
```bash
ros2 launch kuka_kr_moveit_config moveit_planning_fake_hardware.launch.py
```

**2. Связь с роботом и гриппер.** Должно появиться `EKI BRIDGE CONNECTED`. Клавиши: `1` закрыть, `0` открыть, `пробел` переключить.
```bash
ros2 run kuka_eki_bridge gripper_bridge --ros-args -p dry_run:=false -p velocity:=0.15
```

**3. Камера и YOLO.** Дождитесь `vision_detect_node ready`.
```bash
~/kuka_venv/bin/python ~/kuka_ws/install/kuka_ros2_demo/lib/kuka_ros2_demo/detect_node
```
В старых заметках здесь был параметр `homography_path:=.../aruco_homography.npy`. Сейчас его указывать не нужно: этот файл для 640x480, а нода работает в 1280x960 и сама берёт правильный.

**4. Сервер движений**
```bash
ros2 run kuka_ros2_demo control_server
```

**5. Координатор**
```bash
ros2 run kuka_ros2_demo pick_place_coordinator
```

**6. Команды:** меню
```bash
ros2 run kuka_ros2_demo voice_terminal_mock
```
или голос
```bash
ros2 launch kuka_ros2_demo interactive_demo.launch.py mic_gain:=2.0
```

Для цветных кубиков вместо шага 3 запускается `ros2 run kuka_ros2_demo vision_node` (камера одна, одновременно обе ноды её не откроют).

## Раскладка на поднос

Уберите всё с подноса и сбросьте состояние (не делайте этого во время раскладки):
```bash
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: tray_reset}"
```
Запустите раскладку:
```bash
ros2 topic pub --once /voice_command std_msgs/msg/String "{data: tray}"
```

## Режимы в `pick_place_constants.py`

| Флаг | Сейчас | Что делает |
|---|---|---|
| `POINT_ONLY_MODE` | `False` | `True`: робот только показывает на деталь |
| `LIFT_TEST_MODE` | `True` | `True`: поднимает деталь и кладёт обратно. `False`: переносит на второй стол |
| `TRAY_DRY_RUN` | `False` | `True`: раскладка на поднос без захвата |

## Обучение

Съёмка: `src/kuka_ros2_demo/training/capture_tools7_hd.sh`. Обучение: `datasets/tools/train_tools7_hd.sh`. Подробно: [`training/README.md`](../src/kuka_ros2_demo/training/README.md).
