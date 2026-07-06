# EV-Bot — Three-MCU Differential-Drive Robot with CAN Bus, WiFi UI & Tilt Remote

A ground-up robotics platform built to exercise real embedded-systems practice:
a **CAN-networked two-board vehicle architecture** (like an automotive
ECU/gateway split), a FreeRTOS control node, a WiFi/ESP-NOW telemetry brain,
and a handheld motion controller with an interactive OLED menu.

**Author:** Labib Serj · [LinkedIn](https://www.linkedin.com/in/labib-serj-466195199) · [GitHub](https://github.com/labibserj)

---

## System architecture

```
┌─────────────────────┐   ESP-NOW (ch1)   ┌──────────────────────┐
│ XIAO ESP32-C6        │◄─────────────────►│ ESP32-S3 BRAIN       │
│ handheld controller  │  drive / ctrl /   │ WiFi AP + WebSocket  │
│ MPU6050 tilt drive   │  telemetry        │ UI, LED effects,     │
│ SH1106 OLED menu     │                   │ OTA, CAN bridge      │
└─────────────────────┘                    └──────────┬───────────┘
                                             MCP2515  │ SPI
                                          CAN 500kbps │ (0x100 / 0x200 / 0x201)
                                             MCP2515  │ SPI
                                           ┌──────────┴───────────┐
                                           │ NUCLEO F446RE NODE   │
                                           │ FreeRTOS (3 tasks)   │
                                           │ motors · servo · FSM │
                                           │ HC-SR04 · VL53L0X    │
                                           │ cliff IR · encoder   │
                                           └──────────────────────┘
```

- **Nucleo F446RE (control node):** FreeRTOS with three tasks — `SensorTask`
  (HC-SR04 front ranging, VL53L0X rear laser, cliff IR, wheel-encoder speed),
  `ControlTask` (manual drive / autonomous obstacle-avoidance FSM, safety
  latching), `ComTask` (sole owner of the MCP2515, command RX + telemetry TX).
- **ESP32-S3 (brain):** WiFi AP hosting a WebSocket control page (joystick,
  telemetry tiles, LED effect studio), ElegantOTA updates, MCP2515 CAN bridge,
  and an ESP-NOW link to the handheld.
- **XIAO ESP32-C6 (handheld):** MPU6050 tilt-to-drive with a hold-to-drive
  deadman, and a 7-screen OLED menu — live radar plot, speed, rear-laser
  proximity, attitude, plus remote control of drive mode, speed and LED
  effects over a compact ESP-NOW control packet.

## Highlights

- **Automotive-style CAN protocol** (500 kbps, 11-bit IDs): `0x100` command
  frame ESP→Nucleo @50 Hz, `0x200`/`0x201` telemetry Nucleo→ESP @20 Hz.
  Full frame layouts in [`docs/CAN_PROTOCOL.md`](docs/CAN_PROTOCOL.md).
- **Sensor bring-up done properly:** VL53L0X time-of-flight rear sensor on
  ST's full API with a custom STM32-HAL platform shim; LM393 slotted encoder
  with EXTI edge counting, a µs-timer glitch filter (chatter rejection
  measured 4989 → 40 counts/rev) and windowed RPM averaging.
- **Safety behaviours:** speed-scaled front stop distance, laser-gated
  reverse blocking, cliff detection, e-stop/resume latching, deadman-gated
  tilt drive, CAN-link-loss detection.
- **Debugged like real hardware:** MCP2515 single-TX-mailbox frame drop found
  and fixed with a bounded TXREQ wait; brownout/power-integrity analysis on
  shared motor/logic rails.

## Repository layout

```
firmware/
  EVBot_Node/   STM32CubeIDE project (F446RE, FreeRTOS, HAL)
  s3-brain/      Arduino sketch — ESP32-S3 WiFi UI + CAN bridge
  xiao-tilt/     Arduino sketch — XIAO C6 tilt controller + OLED menu
docs/
  CAN_PROTOCOL.md   Frame formats and timing
  WIRING.md         Full pin maps for all three boards
hardware/          Schematics / photos (WIP)
```

## Build notes

**Nucleo:** STM32CubeIDE ≥1.19. The ST VL53L0X core API (STSW-IMG005) is
**not redistributed here** for licensing reasons — download it from st.com and
copy `Api/core/inc|src` + `Api/platform/inc` into `Core/Inc` / `Core/Src`
(exclude ST's own `vl53l0x_platform.c`; this repo provides an STM32-HAL
replacement). Details in `firmware/EVBot_Node/README.md`.

**S3 / XIAO:** Arduino IDE with esp32 core ≥3.x. Libraries: `mcp_can`
(coryjfowler), ESPAsyncWebServer + AsyncTCP, ElegantOTA, Adafruit NeoPixel,
Adafruit MPU6050 / SH110X / GFX / BusIO / Unified Sensor.

## License

MIT for project-authored code. Third-party components (ST HAL/CMSIS, ST
VL53L0X API, Arduino libraries) remain under their own licenses.
