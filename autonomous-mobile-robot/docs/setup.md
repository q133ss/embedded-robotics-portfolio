# Установка и запуск

Целевая среда — Ubuntu 24.04 с пакетным репозиторием [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). Команды выполняются из папки `autonomous-mobile-robot`.

```bash
sudo apt update
sudo apt install ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-rviz2 \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-gz-ros2-control \
  ros-jazzy-diff-drive-controller ros-jazzy-joint-state-broadcaster \
  ros-jazzy-robot-localization ros-jazzy-slam-toolbox ros-jazzy-nav2-bringup \
  python3-colcon-common-extensions python3-pil cmake build-essential libegl-mesa0
source /opt/ros/jazzy/setup.bash
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
```

## Построение карты

```bash
ros2 launch amr_bringup amr.launch.py mode:=slam
```

Робот сам выбирает цели исследования. В RViz2 наблюдайте за картой и положением робота. Состояние исследователя публикуется в `/amr/exploration_state`. Аргумент `explore:=false` позволяет задавать цели во время картирования через **Nav2 Goal**. Для сохранения карты откройте второй терминал и загрузите окружение проекта.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/engineering_center"
```

## Навигация

Остановите запуск SLAM и запустите заново с опубликованной в проекте картой.

```bash
ros2 launch amr_bringup amr.launch.py mode:=nav
```

Для своей карты задайте `map:="$PWD/maps/engineering_center.yaml"`. Поза старта для штатной карты задана в AMCL. При использовании карты с другим началом координат задайте положение и направление кнопкой **2D Pose Estimate** в RViz2. Кнопка **Nav2 Goal** задаёт точку и ориентацию. Для запуска сценария в другом терминале загрузите те же окружения Jazzy и проекта.

```bash
ros2 run amr_navigation mission tour
ros2 run amr_navigation mission park
```

## Параметры симуляции

| Аргумент | Назначение |
| --- | --- |
| `mode:=sim` | Симуляция и топики робота для диагностики |
| `gui:=false rviz:=false` | Сервер Gazebo с EGL-рендерингом сенсоров |
| `camera:=false` | Отключает RGB-рендеринг при ограниченной производительности |
| `shadows:=true` | Включает динамические тени для демонстрации |
| `explore:=false` | В режиме SLAM оставляет выбор целей оператору |

В виртуальной машине сначала проверьте `gz sim --versions` и запуск `mode:=sim`. Для первого прогона без окон можно использовать `gui:=false rviz:=false`. На Linux с Mesa программный рендеринг включается через `LIBGL_ALWAYS_SOFTWARE=1`. При низкой скорости проверьте `/clock` и частоту `/scan` перед прогоном миссий.
