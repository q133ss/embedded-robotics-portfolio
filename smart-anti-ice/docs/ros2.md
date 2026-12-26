# ROS 2-мост

Пакет `ros2/smart_anti_ice_bridge` превращает телеметрию хаба Raspberry Pi в топики ROS 2. Он ничего не меняет в цепочке ESP32 → USB → `hub.py` → SQLite: нода только опрашивает `http://127.0.0.1:8000/api/latest`. Если ROS 2 остановить, хаб и автомат ESP32 продолжат работать.

Направление данных одностороннее — телеметрия и диагностика. Команды управления зонами намеренно не пробрасываются: по проекту решения принимает автономный контроллер, а Raspberry Pi только наблюдает.

## Топики

| Топик | Тип | Содержимое |
|---|---|---|
| `/anti_ice/telemetry` | `std_msgs/msg/String` | Сырой JSON сэмпла, как его отдаёт хаб |
| `/anti_ice/air_temperature` | `sensor_msgs/msg/Temperature` | Температура воздуха SHT31 |
| `/anti_ice/humidity` | `std_msgs/msg/Float32` | Относительная влажность, % |
| `/anti_ice/precipitation` | `std_msgs/msg/Bool` | Контактный датчик осадков |
| `/anti_ice/zone1/surface_temperature`, `/zone2/...` | `sensor_msgs/msg/Temperature` | Поверхность желоба и трубы |
| `/anti_ice/zone1/cable_temperature`, `/zone2/...` | `sensor_msgs/msg/Temperature` | Зона греющего кабеля |
| `/anti_ice/zone1/current_a`, `/zone2/...` | `std_msgs/msg/Float32` | Ток зоны; публикуется только когда поле `current_a` не `null` |
| `/anti_ice/zone1/heating_command`, `/zone2/...` | `std_msgs/msg/Bool` | Команда обогрева зоны от автомата ESP32 |
| `/anti_ice/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Свежесть данных, состояние каждой зоны, значения полей |

Правила диагностики:

- `OK` — данные свежие (моложе `stale_after_s`, по умолчанию 4 с) и зона не в аварии;
- `ERROR` — аварийное состояние зоны (`sensor_fault`, `overheat`, `blocked`, `unexpected_current`), устаревшие данные или недоступный хаб;
- устаревшие значения в топики не публикуются, чтобы `rqt_plot` и ROS 2-запись не показывали старьё как текущие показания.

## Сборка

Нужен установленный ROS 2 (Humble на Ubuntu 22.04 или Jazzy на Ubuntu 24.04) и `colcon`. Пакет на `ament_python`, компиляция C++ не требуется.

```bash
mkdir -p ~/ros2_ws/src
cp -R ros2/smart_anti_ice_bridge ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --packages-select smart_anti_ice_bridge
source install/setup.bash
```

Пакет также можно поставить в существующий workspace симлинком: `ln -s "$PWD/ros2/smart_anti_ice_bridge" ~/ros2_ws/src/`.

## Запуск

Сначала должен работать хаб (`systemctl status smart-anti-ice`, `curl http://127.0.0.1:8000/api/latest`).

```bash
ros2 launch smart_anti_ice_bridge bridge.launch.py
# другой адрес хаба:
ros2 launch smart_anti_ice_bridge bridge.launch.py hub_url:=http://192.168.1.50:8000/api/latest
```

Проверка в соседних терминалах:

```bash
ros2 topic list | grep anti_ice
ros2 topic echo /anti_ice/telemetry --once
ros2 topic echo /anti_ice/zone1/heating_command
ros2 topic hz /anti_ice/telemetry
ros2 run rqt_plot rqt_plot /anti_ice/zone1/surface_temperature/data /anti_ice/zone2/surface_temperature/data
```

Запись сессии для отчёта или демонстрации:

```bash
ros2 bag record -o anti_ice_session /anti_ice/telemetry /anti_ice/diagnostics /anti_ice/zone1/surface_temperature /anti_ice/zone1/cable_temperature /anti_ice/zone2/surface_temperature /anti_ice/zone2/cable_temperature /anti_ice/zone1/heating_command /anti_ice/zone2/heating_command
```

## Параметры ноды

| Параметр | По умолчанию | Назначение |
|---|---|---|
| `hub_url` | `http://127.0.0.1:8000/api/latest` | Адрес API хаба |
| `poll_period_s` | `1.0` | Период опроса, с |
| `stale_after_s` | `4.0` | Возраст, после которого данные считаются устаревшими |
| `frame_id` | `anti_ice` | `header.frame_id` для сообщений `Temperature` |

## Тесты

Логика, не зависящая от `rclpy` (свежесть, разбор ответа хаба, статусы зон, значения для диагностики), вынесена в `telemetry.py` и покрыта тестами, которые идут без ROS 2:

```bash
python3 -m unittest discover -s ros2/smart_anti_ice_bridge/test -p "test_*.py"
```

Сам узел `bridge.py` требует `rclpy`. Пакет собран через `colcon` и проверен end-to-end в ROS 2 Jazzy (Ubuntu 24.04, WSL): эмулятор ESP32 пишет JSON Lines в псевдотерминал, `hub.py` читает его как последовательный порт и отдаёт `/api/latest`, нода публикует топики. Подтверждено: `ros2 topic list` показывает все топики из таблицы, `ros2 topic echo` отдаёт `telemetry`, `zone1/surface_temperature`, `zone2/heating_command`; в фазе обрыва датчика трубы диагностика приходит с сообщениями `sensor_fault: sensor fault: temperature probe reading is invalid` и `blocked: gutter blocked: drain pipe is unavailable for meltwater`.

В CI (`.github/workflows/ci.yml`) джоб `ros2` собирает пакет в контейнере `ros:jazzy-ros-base` и проверяет, что `ros2 pkg executables` видит `telemetry_bridge`; офлайн-тесты логики идут в джобе `native-tests`.
