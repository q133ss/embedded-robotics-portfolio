# Embedded & Robotics Portfolio

ESP32 firmware, a Raspberry Pi telemetry hub and a small ROS 2 bridge, wired together as one project: **Smart Anti-Ice**, an anti-ice controller for a roof gutter and a downspout.

## Projects

| Project | What it is | Stack |
|---|---|---|
| [Smart Anti-Ice](smart-anti-ice/) | The ESP32 decides when to heat the gutter and the downspout and blocks gutter heating whenever the pipe cannot take meltwater. A Raspberry Pi saves the telemetry it receives over USB to SQLite and serves a local dashboard. | ESP32, C++17, PlatformIO, WebAssembly, Python, SQLite, systemd, ROS 2 |

## Smart Anti-Ice at a glance

![System sketch: object, bench, key interlock rule](smart-anti-ice/docs/sketch.png)

![Dashboard in the "Талая вода" scenario](smart-anti-ice/docs/dashboard.png)

**Try it without hardware.** The browser demo runs the same C++ state machine as the firmware, compiled to WebAssembly:

```bash
python3 -m http.server 8000 --bind 127.0.0.1 --directory smart-anti-ice/demo
# open http://127.0.0.1:8000
```

### What is worth looking at

- **Firmware architecture.** `firmware/include/controller.h` is pure C++ with no Arduino dependencies. The same code runs on the ESP32, in host tests and in the WebAssembly demo, so the control logic can be tested on a laptop.
- **Safety logic.** Hysteresis, a drying timer, latched `overheat` and `unexpected_current` alarms, a cascade interlock ("pipe unavailable -> gutter blocked"), a forced drain-support mode, and 32-bit `millis()` wrap-around handling.
- **Telemetry path.** JSON Lines at 1 Hz over USB, validated field by field by `hub.py`, stored in SQLite (WAL), served only on loopback, exported to CSV.
- **Raspberry Pi deployment.** `deploy/install.sh`, a systemd unit, a udev rule for a stable `/dev/smart-anti-ice`, SQLite retention pruning and a runbook in [docs/raspberry-pi.md](smart-anti-ice/docs/raspberry-pi.md).
- **Power stage.** [docs/power-stage.md](smart-anti-ice/docs/power-stage.md) specifies a 12 V MOSFET + INA219 build (not assembled yet); the `esp32dev_power` firmware environment reads two current sensors and feeds overcurrent detection into the state machine.
- **ROS 2 bridge.** `ros2/smart_anti_ice_bridge` republishes hub telemetry as ROS 2 topics and `DiagnosticArray`, see [docs/ros2.md](smart-anti-ice/docs/ros2.md). Built with colcon and run end-to-end under ROS 2 Jazzy: emulated ESP32 stream → hub → topics and diagnostics.
- **CI.** Host tests, both firmware environments and a WebAssembly drift check run on every push.

### Repository layout

```
smart-anti-ice/
  firmware/    ESP32 firmware (PlatformIO, C++17)
  hub.py       USB telemetry -> SQLite -> local HTTP API
  demo/        browser demo, same controller compiled to WebAssembly
  deploy/      systemd unit, udev rule, install.sh
  ros2/        ROS 2 bridge package (ament_python)
  docs/        bench, power stage, Raspberry Pi, ROS 2, system sketch
  tests/       host tests for the controller and the hub
.github/workflows/ci.yml
```

### Honest status

This is a learning project: there is no physical bench, so there are no photos or videos. It is verified by emulation and tests instead: the browser demo runs the same C++ controller through WebAssembly, the C++ scenario tests and the Python tests run in CI, and PlatformIO builds both firmware environments (`esp32dev` for the LED bench, `esp32dev_power` with two INA219 sensors). The system sketch above is a rendered drawing (`docs/sketch.svg`), not a photograph of paper. The power stage is a specification and has not been assembled or measured; overcurrent detection is simulated in the demo and implemented in firmware, but unverified on real hardware. 230 V mains heating is out of scope and would need a certified contactor, fuses and a separate electrical design.

## License

[MIT](LICENSE)

## По-русски

Портфолио embedded-проекта: контроллер антиобледенения кровельного желоба и водосточной трубы на ESP32, сбор телеметрии на Raspberry Pi в SQLite, браузерная демонстрация того же автомата через WebAssembly, спецификация силового каскада и ROS 2-мост. Подробности, запуск и честный список ограничений — в [smart-anti-ice/README.md](smart-anti-ice/README.md).
