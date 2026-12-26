# Установка, запуск и управление

Демонстрация полного цикла: [GIF-превью](images/demo.gif) · [видео MP4](images/demo.mp4).

Ubuntu 24.04 LTS · ROS 2 Jazzy · Gazebo Harmonic (Sim 8) · C++17 · Python 3.12 · OpenCV 4 · RViz2.

Сначала настройте пакетный репозиторий ROS 2 для Ubuntu Noble. На чистой системе включите репозиторий Ubuntu Universe и установите источники ROS 2 по официальной инструкции. [Установка ROS 2 Jazzy](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)

Выполните команды из каталога `smart-conveyor`.

```bash
sudo apt update
sudo apt install ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-rviz2 \
  ros-jazzy-cv-bridge python3-opencv python3-colcon-common-extensions \
  python3-rosdep build-essential cmake libegl-mesa0 libgl1-mesa-dri

source /opt/ros/jazzy/setup.bash
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch conveyor_bringup smart_conveyor.launch.py rviz:=true
```

Автоподача повторяет последовательность `red → green → blue → unknown` с интервалом 9 секунд симуляции при настройках по умолчанию. Жёлтая деталь используется для проверки категории `unknown` и направляется в фиолетовый контейнер. Запуск с `gui:=false` поднимает сервер Gazebo с камерой через EGL. [Gazebo Harmonic и ROS 2](https://gazebosim.org/docs/harmonic/ros_installation/)

## Управление

В другом терминале загрузите `install/setup.bash` из каталога проекта.

```bash
ros2 topic pub --once /conveyor/set_speed std_msgs/msg/Float64 '{data: 0.48}'
ros2 service call /conveyor/set_running std_srvs/srv/SetBool '{data: false}'
ros2 service call /conveyor/set_running std_srvs/srv/SetBool '{data: true}'
ros2 service call /conveyor/spawn_part conveyor_interfaces/srv/SpawnPart '{color: blue}'
ros2 topic echo /sorter/events
ros2 topic echo /sorter/statistics --qos-durability transient_local
```

Кнопка паузы Gazebo приостанавливает физику, часы симуляции и движение механизмов. `/conveyor/set_running` управляет приводами и подачей. Значение скорости `0` также останавливает линию. После него задайте положительную скорость и включите привод.

Передайте `config:=/absolute/path/override.yaml`, чтобы переопределить отдельные параметры из [line.yaml](../src/conveyor_bringup/config/line.yaml). Эта конфигурация включает подачу только по команде.

```yaml
simulation:
  sequence: []
  initial_speed: 0.55
```

Топики, сервисы и цикл детали описаны в [architecture.md](architecture.md).
