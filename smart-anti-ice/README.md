# Smart Anti-Ice

> **English summary.** An anti-ice controller for a roof gutter and a downspout. An ESP32 runs a two-zone state machine and blocks gutter heating whenever the drain pipe is unavailable (probe failure, overheat, current while the output is off). A Raspberry Pi stores the telemetry received over USB in SQLite and serves a local dashboard. The same C++ controller is compiled to WebAssembly for the browser demo, tested on the host, and exposed to ROS 2 by a small bridge package. See the [portfolio README](../README.md) for the overview.

![Структурная схема Smart Anti-Ice](docs/system-diagram.png)

*Структурная схема системы (перерисована по ручному эскизу автора; исходник — [`docs/system-diagram.svg`](docs/system-diagram.svg)). Слева — объект и четыре датчика DS18B20, внизу — входы ESP32, команды обогрева и Raspberry Pi с хабом. Оранжевым отмечены греющие кабели и команды обогрева, пунктирной рамкой — входы, которые в автомате не участвуют или служат только для сброса.*

Здесь же лежат [принципиальная логика состояний](#как-работает-автомат), [спецификация силового каскада](docs/power-stage.md) и [ROS 2-мост](docs/ros2.md).

Контроллер антиобледенения кровельного желоба и водосточной трубы. ESP32 решает, когда включать зоны, и блокирует обогрев желоба, когда труба недоступна. Raspberry Pi собирает телеметрию по USB и сохраняет её в SQLite. Проект учебный: физического стенда нет, поэтому всё проверяется эмуляцией (тот же C++ в WebAssembly), хостовыми тестами и сборкой прошивки.

## Что в проекте

| Часть | Где | Чем интересна |
|---|---|---|
| Автомат зон | `firmware/include/controller.h` | Чистый C++17 без Arduino: один код для ESP32, хостовых тестов и WebAssembly |
| Прошивка стенда | `firmware/src/main.cpp` | DS18B20 ×4, SHT31, переключатели, кнопка сброса, JSON Lines по USB; опционально два INA219 |
| Хаб Raspberry Pi | `hub.py` | Валидация каждой строки, SQLite (WAL), ретеншен, HTTP только на loopback, CSV |
| Деплой на Pi | `deploy/` | `install.sh`, systemd-юнит, udev-правило `/dev/smart-anti-ice` |
| Браузерное демо | `demo/` | Тот же автомат, собранный в WebAssembly; сценарии и панель без железа |
| Силовой каскад | `docs/power-stage.md`, окружение `esp32dev_power` | 12 В, MOSFET + INA219: ток после OFF становится реальным измерением |
| ROS 2 | `ros2/smart_anti_ice_bridge` | Топики телеметрии и `DiagnosticArray` поверх локального API хаба |
| CI | `.github/workflows/ci.yml` (в корне репозитория, фильтр по `smart-anti-ice/**`) | Хостовые тесты, обе сборки прошивки, ROS 2-сборка, проверка актуальности `controller.wasm` |

## Как работает автомат

Две зоны: 0 — кровельный желоб, 1 — водосточная труба. У каждой зоны свой гистерезис, таймер догрева и защёлки аварий.

| Состояние | Когда | Выход |
|---|---|---|
| `warm` | Поверхность прогрелась до 4,0 °C | Выкл. |
| `watching` | Поверхность холодная (≤ 3,0 °C), влаги нет | Выкл. |
| `heating` | Поверхность холодная и датчик влаги сработал | Вкл. |
| `drying` | Влага ушла, идёт догрев `dry_ms` (15 с) | Вкл. |
| `manual_off` | Ручное отключение зоны | Выкл. |
| `manual_on` | Ручное включение на `timed_ms` (15 с), затем возврат в `automatic` | Вкл. |
| `sensor_fault` | Нет корректных показаний DS18B20 зоны | Выкл. |
| `overheat` | Кабель ≥ 45 °C; защёлка до сброса при кабеле ≤ 40 °C | Выкл. |
| `unexpected_current` | Ток при выключенном выходе; защёлка до сброса без тока | Выкл. |
| `blocked` | Труба недоступна, поэтому желоб не греется | Выкл. |
| `drain_support` | Желоб греется — труба греется вместе с ним, даже без влаги | Вкл. |

Дополнительные правила:

- **Гистерезис:** включение при поверхности ≤ 3,0 °C, выключение при ≥ 4,0 °C (пороги в `Config`).
- **Каскад:** желоб получает `path_available = труба доступна`. Недоступна — значит обрыв/невалидные показания датчика трубы, `overheat`, `unexpected_current` или ручное отключение трубы.
- **Поддержка отвода:** пока выход желоба включён, труба получает `force_drain = true` и греется.
- **Ручной режим** не обходит аварии и блокировки: при ошибке датчика, перегреве или недоступности трубы он сбрасывается в `automatic`.
- **Переполнение `millis()`:** все интервалы считаются через беззнаковую разницу, сценарий около `UINT32_MAX` есть в тестах.
- **SHT31 и датчик осадков** сейчас идут только в телеметрию; автомат опирается на DS18B20 и переключатели влаги.

## Структура

```
smart-anti-ice/
  firmware/          PlatformIO: include/controller.h, src/main.cpp, platformio.ini
  hub.py             USB -> SQLite -> локальный HTTP API и панель
  demo/              index.html, app.js, controller-wasm.cpp, controller.wasm, build-wasm.sh
  deploy/            smart-anti-ice.service, 99-smart-anti-ice.rules, install.sh
  ros2/              smart_anti_ice_bridge/ (ament_python)
  docs/              system-diagram.svg/png, bench.md, power-stage.md, raspberry-pi.md, ros2.md, dashboard.png
  tests/             controller_test.cpp, test_hub.py
  requirements.txt   pyserial==3.5
```

## Демонстрация в браузере

Из каталога `smart-anti-ice` запусти HTTP-сервер.

```bash
python3 -m http.server 8000 --bind 127.0.0.1 --directory demo
```

В Windows вместо `python3` можно использовать `py -3`. Открой [локальную панель](http://127.0.0.1:8000). Для демо достаточно Python и современного браузера. Готовый WebAssembly-модуль в репозитории собран из того же C++-контроллера, что используется в прошивке ESP32.

![Панель Smart Anti-Ice в сценарии «Талая вода»](docs/dashboard.png)

### Сценарий показа

1. **Талая вода.** Желоб начинает греться, труба поддерживает отвод воды. В этот момент осадков нет.
2. **Вода ушла.** Желоб греется ещё 15 секунд по умолчанию. После догрева обе зоны возвращаются в режим наблюдения.
3. **Снова талая вода → обрыв датчика трубы.** Труба отключается, желоб блокируется. Панель показывает причину у каждой зоны.
4. **Восстановить датчики и связь → перегрев желоба.** Зона блокируется. После восстановления показаний нажми **Сбросить аварию**.
5. **Потеря связи с Raspberry Pi.** В панели остаётся последнее полученное состояние. Во время потери связи можно подать сигнал «Вода ушла» и дождаться окончания догрева. После восстановления панель покажет актуальное состояние автономного контроллера.

Демо также показывает ограниченное по времени ручное включение, настройку порогов с гистерезисом, реакцию на смоделированный ток после команды выключения и экспорт журнала. Энергия рассчитывается по модельной мощности 80 Вт для желоба и 60 Вт для трубы. Эти значения используются только в браузере.

## Стенд и Raspberry Pi

Прошивка рассчитана на ESP32 Dev Module. Стендовое окружение `esp32dev` управляет двумя светодиодами; силовое `esp32dev_power` добавляет два INA219. Датчики температуры — четыре DS18B20, SHT31 отвечает за воздух, контактные переключатели имитируют воду и осадки.

```bash
pio run -d firmware                                  # стенд со светодиодами
pio run -d firmware -t upload
pio run -d firmware -e esp32dev_power                # силовой вариант, см. docs/power-stage.md
```

Распиновка и таблица проверок — в [docs/bench.md](docs/bench.md). Хаб на Raspberry Pi ставится одним скриптом и работает как systemd-сервис: [docs/raspberry-pi.md](docs/raspberry-pi.md). Вручную:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python hub.py --serial /dev/smart-anti-ice --retention-days 30
```

Открой [монитор USB-стенда](http://127.0.0.1:8000/?live) на Raspberry Pi. Сервер слушает loopback, с ноутбука — через `ssh -L 8000:127.0.0.1:8000 user@raspberrypi`. Монитор показывает состояние и экспортирует последние 3600 сообщений; `--retention-days N` чистит записи старше N дней (`0` — хранить всё). На стенде пороги заданы в прошивке, авария сбрасывается кнопкой.

## Силовой каскад и ROS 2

- [docs/power-stage.md](docs/power-stage.md) — спецификация низковольтного (12 В) каскада: MOSFET IRLZ44N, INA219 по зонам (0x40/0x41), предохранитель и термозащита, порядок первого включения. В сборке `esp32dev_power` поле `current_a` появляется в телеметрии, а ток при выключенном выходе дольше 1,5 с переводит зону в `unexpected_current`.
- [docs/ros2.md](docs/ros2.md) — пакет `ros2/smart_anti_ice_bridge`: топики `/anti_ice/...` и `diagnostic_msgs/DiagnosticArray`, launch-файл, примеры `ros2 topic echo` и `ros2 bag record`. Мост только читает `/api/latest` хаба и не вмешивается в автономный автомат. Пакет собран через `colcon` и проверен end-to-end в ROS 2 Jazzy на эмуляторе ESP32 (PTY → `hub.py` → топики и диагностика).

## Проверка и сборка

```bash
# C++-автомат
g++ -std=c++17 -Wall -Wextra -Werror -I firmware/include tests/controller_test.cpp -o /tmp/smart-anti-ice-test
/tmp/smart-anti-ice-test
# хаб (валидация, ретеншен, HTTP API) и офлайн-логика ROS 2-моста
python3 -m unittest discover -s tests -p "test_*.py"
python3 -m unittest discover -s ros2/smart_anti_ice_bridge/test -p "test_*.py"
# WebAssembly-модуль (нужны Clang и LLD с поддержкой wasm32)
sh demo/build-wasm.sh
```

Всё это выполняет `.github/workflows/ci.yml`: хостовые тесты, сборку обоих окружений PlatformIO и проверку, что закоммиченный `controller.wasm` совпадает с результатом пересборки (джоб `wasm` закреплён на Ubuntu 24.04 с `clang-18`/`lld-18`, чтобы сравнение байт в байт не зависело от версии компилятора на раннере).

## Ограничения

- Проект учебный: физического стенда нет, фото и видео не прилагаются. Проверка — эмуляция в браузере (тот же `controller.h` через WebAssembly), хостовые тесты C++ и Python, сборка обоих окружений PlatformIO в CI.
- Силовой каскад — спецификация: окружение `esp32dev_power` собирается, но на реальной нагрузке не проверялось. Обнаружение тока после OFF в эмуляции моделируется программно.
- Реальный сетевой обогрев требует отдельного электротехнического проекта и независимых аппаратных защит.
- Осадки и SHT31 пока только телеметрия.

[Фото водостока на Wikimedia Commons](https://commons.wikimedia.org/wiki/File:Large_icicle_coming_out_of_roof_gutter.jpg) · [CC0 1.0](https://creativecommons.org/publicdomain/zero/1.0/)
