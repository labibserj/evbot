# EV-Bot Wiring

## Nucleo F446RE (control node)

| Peripheral | Signal | Pin | Notes |
|---|---|---|---|
| MCP2515 (SPI1) | SCK / MISO / MOSI | PA5 / PA6 / PA7 | 8 MHz crystal module |
| | CS | PB6 | |
| TB6612FNG | PWMA / PWMB | PA8 / PA9 | TIM1 CH1/CH2 |
| | AIN1 / AIN2 | PC0 / PC1 | |
| | BIN1 / BIN2 | PC2 / PC3 | |
| | STBY | PC4 | |
| HC-SR04 | TRIG / ECHO | PC5 / PA10 | TIM2 = 1 MHz µs timebase |
| Scanner servo | PWM | PB0 | TIM3 CH3, 1 MHz timebase (CCR = µs) |
| Cliff IR (TCRT5000) | OUT | PC7 | |
| Wheel encoder (LM393) | D0 | **PA0** | EXTI0 rising, pull-down; A0 unused |
| VL53L0X rear laser | SCL / SDA | **PB8 / PB7** | I2C1 @400 kHz, 3V3 only |

Notes:
- Encoder + VL53L0X are powered from **3V3** (not 5 V).
- Old rear IR on PC6 is retired — replaced by the VL53L0X.
- Encoder: `ENCODER_SLOTS_PER_REV = 40` (measured), 3 ms EXTI glitch filter,
  250 ms RPM averaging window.

## ESP32-S3 DevKitC-1 (brain)

| Peripheral | Signal | Pin |
|---|---|---|
| MCP2515 | SCK / MISO / MOSI / CS | 12 / 13 / 11 / 10 |
| Onboard WS2812 | DIN | 48 |
| External RGB | R / G / B | 18 / 8 / 21 |
| WS2812 strip ×7 | DIN | 38 |

WiFi: AP `EV-Bot` (192.168.4.1), AP pinned to **channel 1** so ESP-NOW and the
web UI coexist. OTA at `/update`.

## XIAO ESP32-C6 (handheld)

| Peripheral | Signal | Pin |
|---|---|---|
| MPU6050 + SH1106 OLED | SDA / SCL | 22 / 23 |
| Proximity LED (PWM) | — | 15 |
| Deadman-armed LED | — | 2 |
| Deadman button (hold-to-drive) | — | 20 |
| Right button (tap = next screen, hold = adjust) | — | 0 |
| Left button (tap = prev screen, hold = adjust) | — | 1 |

## Power

3S LiPo → motors direct (TB6612 VM); logic via buck converter. Bulk
capacitance (≥470 µF) on the buck output is required to ride through motor
inrush — without it the S3 can brown out on launch/reverse. Star-ground at
the battery; keep motor return current out of the logic ground path.
