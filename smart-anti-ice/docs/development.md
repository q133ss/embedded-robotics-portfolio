# Сборка, проверка и структура

## Структура

```
smart-anti-ice/
  firmware/          PlatformIO: include/controller.h, src/main.cpp, platformio.ini
  hub.py             USB -> SQLite -> локальный HTTP API и панель
  demo/              index.html, app.js, controller-wasm.cpp, controller.wasm, build-wasm.sh
  deploy/            smart-anti-ice.service, 99-smart-anti-ice.rules, install.sh
  ros2/              smart_anti_ice_bridge/ (ament_python)
  docs/              system-diagram.svg/png, controller.md, bench.md, power-stage.md,
                     raspberry-pi.md, ros2.md, demo.md, dashboard.png
  tests/             controller_test.cpp, test_hub.py
  requirements.txt   pyserial==3.5
```

## Прошивка

```bash
pio run -d firmware                                  # стенд со светодиодами
pio run -d firmware -t upload
pio run -d firmware -e esp32dev_power                # силовой вариант, см. power-stage.md
```

## Хаб на Raspberry Pi

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python hub.py --serial /dev/smart-anti-ice --retention-days 30
```

Подробно — в [raspberry-pi.md](raspberry-pi.md).

## Тесты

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

Всё это выполняет `.github/workflows/ci.yml` (в корне репозитория, с фильтром по `smart-anti-ice/**`): хостовые тесты, сборку обоих окружений PlatformIO, ROS 2-сборку и проверку, что закоммиченный `controller.wasm` совпадает с результатом пересборки. Джоб `wasm` закреплён на Ubuntu 24.04 с `clang-18`/`lld-18`, чтобы сравнение байт в байт не зависело от версии компилятора на раннере.
