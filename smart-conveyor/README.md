# Smart Conveyor

![Сортировочная линия в Gazebo](docs/images/gazebo.png)

![Полный цикл сортировки: Gazebo и RViz2](docs/images/demo.gif)

*Полный цикл сортировки, 49 с (GIF-превью; [исходное видео MP4](docs/images/demo.mp4)) · [Камера и статистика в RViz2](docs/images/rviz.png)*

**Задача:** сортировать детали по цвету на ленточном конвейере. RGB-камера осматривает деталь, ROS 2 выбирает контейнер (красный, зелёный, синий или «неизвестно»), поворотный лоток направляет деталь под действием силы тяжести. Счётчик обновляется только после фактической посадки в контейнер — это проверяет физика Gazebo.

## Быстрый старт

Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic (Sim 8). Из каталога `smart-conveyor`:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch conveyor_bringup smart_conveyor.launch.py rviz:=true
python3 tests/acceptance.py        # приёмочные прогоны, в отдельном терминале после source
```

Зависимости (`ros-jazzy-ros-gz`, `ros-jazzy-rviz2`, `ros-jazzy-cv-bridge`, OpenCV), управление сервисами и override-конфиг — в [docs/usage.md](docs/usage.md).

## Что внутри

- **`conveyor_gazebo`** — C++-плагин Gazebo и нода `conveyor_plant`: подача, физика ленты, шарнир лотка, контроль посадки.
- **`conveyor_nodes`** — три независимых узла: распознавание по HSV (OpenCV), маршрутизация по оставшемуся времени, статистика и панель для RViz2.
- **`conveyor_interfaces`** — 6 типов сообщений и сервис `SpawnPart`.
- **`conveyor_bringup`** — сцена, конфигурация, мост `ros_gz_bridge`, RViz2 и общий launch.
- Подробно — [docs/architecture.md](docs/architecture.md): поток данных, цикл детали, все топики и сервисы.

## Проверено

| Сценарий | Результат |
| --- | --- |
| Две штатные серии по 32 детали | 32/32 (100%) в каждой, счётчики совпали с посадками |
| Пауза, остановка, возобновление, смена скорости | 8/8 |
| Деталь без результата распознавания | 1/1, маршрут `unknown` |
| Интервал подачи по умолчанию | 9,000 с симуляции, 4/4 |
| Чистый Ubuntu 24.04 chroot | зависимости, сборка 4 пакетов, сценарий без распознавания |

Как запускать и что именно проверяется — в [docs/testing.md](docs/testing.md) и [docs/test-results.json](docs/test-results.json).

## Ограничения

- Рабочая зона пропускает одну деталь за цикл; занятый лоток и его возврат могут увеличить интервал подачи.
- Модель привода ленты прикладывает продольную силу к детали в зоне контакта; геометрия ленты и роликов статическая.
- HSV-диапазоны настроены под освещение и материалы сцены. Для физического прототипа понадобятся энкодер, датчики посадки, калибровка камеры и `ros2_control`.
- Статистика хранится до завершения прогона.

## Подробнее

[Архитектура и интерфейсы](docs/architecture.md) · [Установка и управление](docs/usage.md) · [Приёмочные проверки](docs/testing.md) · [Видео демонстрации](docs/images/demo.mp4)

Лицензия [MIT](LICENSE).

---

**English summary.** A ROS 2 sorting line prototype: an RGB camera inspects a part on a conveyor, ROS 2 picks a bin, and a pivoting chute sends the part into it under gravity. Physics runs in Gazebo Harmonic, perception in OpenCV, statistics and camera feed in RViz2. Acceptance runs: 32/32 parts sorted correctly in both full runs.
