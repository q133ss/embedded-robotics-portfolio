# Autonomous Mobile Robot

![Инженерный центр в Gazebo](docs/images/gazebo-overview.jpg)

![Объезд внезапного препятствия](docs/images/demo.gif)

[Видео демонстрации, 1:08](docs/images/demo.mp4) · [Объезд препятствия, 21 с](docs/images/obstacle-demo.mp4) · [Галерея и таймкоды](docs/demos.md)

**Задача.** Робот исследует инженерный центр с 360° LiDAR, строит карту через SLAM Toolbox и выполняет цели Nav2 на сохранённой карте. В Gazebo проверены объезд препятствий, остановка при блокировке, проход коридора шириной 1,14 м и парковка.

## Быстрый старт

Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic. Команды выполняются из каталога `autonomous-mobile-robot`.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch amr_bringup amr.launch.py mode:=nav
```

[Зависимости и запуск](docs/setup.md) · [Архитектура ROS 2](docs/architecture.md) · [Сценарии](docs/demos.md) · [Результаты испытаний](docs/testing.md) · [Лицензия MIT](LICENSE)

---

**English summary.** A custom differential-drive robot explores and maps an engineering center in Gazebo. ROS 2 Jazzy integrates LiDAR, SLAM Toolbox, AMCL and Nav2 for autonomous navigation, obstacle avoidance and pose-based parking.
