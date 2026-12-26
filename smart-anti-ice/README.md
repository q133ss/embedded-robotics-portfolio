# Smart Anti-Ice

> **English summary.** ESP32 anti-ice controller for a roof gutter and a downspout: a two-zone C++ state machine blocks gutter heating whenever the drain pipe is unavailable. A Raspberry Pi hub stores telemetry in SQLite and serves a local dashboard. The same C++ runs in a WebAssembly browser demo, host tests and a small ROS 2 bridge. Learning project: verified by emulation and tests, no physical bench.

![Структурная схема Smart Anti-Ice](docs/system-diagram.png)

*Структурная схема (перерисована по ручному эскизу автора; исходник — [`docs/system-diagram.svg`](docs/system-diagram.svg)).*

**Задача:** не дать желобу и водосточной трубе обледенеть. ESP32 по датчикам температуры и влаги решает, когда греть зоны, и блокирует обогрев желоба, если труба недоступна (обрыв датчика, перегрев, ток при выключенном выходе, ручное отключение). Raspberry Pi собирает телеметрию по USB.

## Быстрый старт

```bash
python3 -m http.server 8000 --bind 127.0.0.1 --directory demo   # из каталога smart-anti-ice
```

Открой [http://127.0.0.1:8000](http://127.0.0.1:8000) — браузерная эмуляция с тем же C++-автоматом через WebAssembly. Сценарий показа — в [docs/demo.md](docs/demo.md).

## Что внутри

- **Автомат зон** — `firmware/include/controller.h`: чистый C++17, 11 состояний, гистерезис 3/4 °C, догрев 15 с, защёлки аварий.
- **Прошивка ESP32** — `firmware/src/main.cpp`: DS18B20 ×4, SHT31, переключатели влаги и осадков, кнопка сброса, JSON Lines 1 Гц по USB. Окружения `esp32dev` (светодиоды) и `esp32dev_power` (+ 2 × INA219).
- **Хаб Raspberry Pi** — `hub.py`, `deploy/`: SQLite, ретеншен, панель и CSV, systemd-сервис.
- **ROS 2-мост** — `ros2/smart_anti_ice_bridge`: топики `/anti_ice/...` и `DiagnosticArray`.
- **Логика и правила** — [docs/controller.md](docs/controller.md).

## Проверено

| Что | Как |
| --- | --- |
| Автомат C++ | хостовые сценарные тесты, включая ручной режим и переполнение `millis()` |
| Хаб | 8 тестов Python: валидация, ретеншен, HTTP API, CSV |
| ROS 2-мост | 12 офлайн-тестов; `colcon build` и end-to-end в ROS 2 Jazzy на эмуляторе ESP32 |
| Прошивка | PlatformIO собирает `esp32dev` и `esp32dev_power` |
| Демо | `controller.wasm` пересобирается из `controller.h` и сверяется в CI |

## Ограничения

- Проект учебный: физического стенда нет, фото и видео не прилагаются.
- Силовой каскад (12 В, MOSFET + INA219) — спецификация, на реальной нагрузке не проверялся; 230 В вне рамок.
- SHT31 и датчик осадков идут только в телеметрию.

## Подробнее

[Логика автомата](docs/controller.md) · [Демо и сценарий](docs/demo.md) · [Стенд и распиновка](docs/bench.md) · [Силовой каскад](docs/power-stage.md) · [Raspberry Pi](docs/raspberry-pi.md) · [ROS 2](docs/ros2.md) · [Сборка, тесты и структура](docs/development.md)

[Фото водостока на Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Large_icicle_coming_out_of_roof_gutter.jpg) · [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/)
