# Raspberry Pi: хаб как systemd-сервис

`hub.py` читает JSON Lines с ESP32 по USB, проверяет каждую строку и пишет её в SQLite. Наружу открыт только HTTP-интерфейс на loopback: панель, `/api/latest` и `/api/history.csv`. Прошивка ESP32 от Raspberry Pi не зависит: остановка сервиса не влияет на автомат зон.

## Что нужно

- Raspberry Pi OS (Bookworm или новее) или Debian/Ubuntu с Python 3.11+ и пакетом `python3-venv`.
- Пользователь, от имени которого работает сервис, должен быть в группе `dialout` (обычно это `pi` или ваш пользователь).
- USB-UART мост ESP32: CP210x, CH340 или FTDI.

## Автоматическая установка

```bash
sudo sh deploy/install.sh                 # по умолчанию: /opt/smart-anti-ice, пользователь из SUDO_USER
# или явно:
sudo PREFIX=/opt/smart-anti-ice SERVICE_USER=pi sh deploy/install.sh
```

Скрипт:

1. Копирует `hub.py`, `demo/` и `requirements.txt` в `$PREFIX`.
2. Создаёт `$PREFIX/.venv` и ставит туда `pyserial==3.5`.
3. Устанавливает udev-правило `/etc/udev/rules.d/99-smart-anti-ice.rules`: мост получает стабильное имя `/dev/smart-anti-ice`.
4. Ставит и запускает юнит `smart-anti-ice.service` с `Restart=always`.

Проверка:

```bash
systemctl status smart-anti-ice.service
journalctl -u smart-anti-ice -f
curl -s http://127.0.0.1:8000/api/latest | head -c 300
```

С ноутбука панель доступна через SSH-туннель, потому что сервер слушает только loopback:

```bash
ssh -L 8000:127.0.0.1:8000 user@raspberrypi
# затем открыть http://127.0.0.1:8000/?live
```

## Ручной запуск без установки

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python hub.py --serial /dev/smart-anti-ice --db telemetry.sqlite3 --retention-days 30
```

На Windows: `.venv\Scripts\python.exe hub.py --serial COM5 --retention-days 30`.

## Ретеншен базы

При 1 Гц одна строка вместе с JSON-сэмплом занимает порядка 350 байт, то есть около 30 МБ в сутки. `--retention-days N` удаляет записи старше N дней при старте и далее примерно раз в час (каждые 3600 принятых сообщений); `0` отключает очистку. По `received_at` создан индекс. Размер файла после `DELETE` не уменьшается сразу — SQLite переиспользует освободившиеся страницы, а при необходимости можно сделать `VACUUM`.

## Диагностика

| Симптом | Что проверить |
|---|---|
| `Journal` пишет `USB telemetry connected`, но `/api/latest` возвращает `null` | Порт верный, но строки не проходят `parse_telemetry`: скорость должна быть 115200, прошивка должна публиковать JSON с `"version":1` |
| `Telemetry unavailable: ... Permission denied` | Пользователь сервиса не в группе `dialout` или не перезагружены правила udev |
| Нет `/dev/smart-anti-ice` | Не тот USB-UART мост; проверьте `lsusb` и добавьте VID:PID в `deploy/99-smart-anti-ice.rules` |
| Панель `?live` пишет «Ожидание данных ESP32» | ESP32 не питается, открыт последовательный монитор в другом процессе или неверный порт |

## Удаление

```bash
sudo systemctl disable --now smart-anti-ice.service
sudo rm /etc/systemd/system/smart-anti-ice.service /etc/udev/rules.d/99-smart-anti-ice.rules
sudo rm -rf /opt/smart-anti-ice
sudo systemctl daemon-reload && sudo udevadm control --reload-rules
```
