# EV-Bot CAN Protocol

Bus: **500 kbps**, standard 11-bit identifiers, MCP2515 controllers (8 MHz
crystal) on both nodes over SPI.

## 0x100 — Command (ESP32-S3 → Nucleo, 50 Hz)

| Byte | Field | Notes |
|------|-------|-------|
| 0 | mode | 0 = MANUAL/TILT, 1 = AUTO |
| 1 | x | int8, turn −100..100 |
| 2 | y | int8, forward −100..100 |
| 3 | servo | scanner angle 0–180 |
| 4 | flags | bit0 = e-stop, bit1 = resume pulse (one-shot) |
| 5 | speed | max/cruise speed 20–100 % |
| 6–7 | — | reserved (0) |

TILT mode is S3-local: the XIAO's tilt axes are injected into x/y and sent as
MANUAL, so the Nucleo firmware needs no knowledge of the handheld.

## 0x200 — Telemetry (Nucleo → ESP32-S3, 20 Hz)

| Byte | Field | Notes |
|------|-------|-------|
| 0–1 | dist | uint16 LE, front HC-SR04 distance (cm, 999 = none) |
| 2 | rear | rear obstacle flag (laser-derived: valid && mm < REAR_STOP_MM) |
| 3 | cliff | cliff/edge IR flag |
| 4 | servo | servo angle echo |
| 5 | state | 0 CLEAR · 1 CAUTION · 2 HALTED · 3 AUTO · 4 REAR STOP |
| 6 | L | int8, last left motor command |
| 7 | R | int8, last right motor command |

## 0x201 — Extended telemetry (Nucleo → ESP32-S3, 20 Hz)

| Byte | Field | Notes |
|------|-------|-------|
| 0–1 | rear_mm | uint16 LE, VL53L0X rear distance (mm) |
| 2–3 | speed_rpm | uint16 LE, wheel speed from slotted encoder |
| 4 | rear_valid | 1 = laser RangeStatus OK; invalid reads as *unknown*, never *clear* |
| 5–7 | — | reserved (0) |

### TX-path note

The Nucleo's MCP2515 driver uses TXB0 only. Sending 0x200 and 0x201
back-to-back requires waiting for the previous TXREQ to clear — a bounded
(~2 ms timeout) wait in `MCP2515_Send()`; without it the second frame is
silently dropped every cycle (frame time ≈ 250 µs at 500 kbps).

## ESP-NOW link (S3 ↔ XIAO, channel 1)

| Pkt | Dir | Payload |
|-----|-----|---------|
| `PKT_DRIVE` (10) | XIAO→S3, 50 Hz | x, y, deadman, servo, resume |
| `PKT_TLM` (11) | S3→XIAO, 10 Hz | front dist, state, rear/cliff flags, servo, rear_mm, speed_rpm |
| `PKT_CTRL` (12) | XIAO→S3, on change | field (0 mode / 1 speed / 2 fx), int16 value |
