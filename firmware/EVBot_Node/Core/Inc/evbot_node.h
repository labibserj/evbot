/*
 * evbot_node.h — EV-Bot Nucleo F446RE application (motors, sensors, servo, FSM)
 * Author: Labib Serj
 *
 * CHANGES (rear IR -> VL53L0X laser, + wheel encoder):
 *   - rear obstacle flag is now derived from the laser (valid && mm < REAR_STOP_MM),
 *     so the FSM and the 0x200 telemetry byte are unchanged.
 *   - NEW 0x201 telemetry frame carries rear distance (mm) + wheel speed (rpm).
 *   - encoder pulses counted via EXTI on PA0 (no timer used).
 */
#ifndef EVBOT_NODE_H
#define EVBOT_NODE_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

// ─── tuning ──────────────────────────────────────────────────────────────────
#define STOP_MIN_CM       7
#define STOP_MAX_CM       24
#define STOP_MARGIN_CM    2
#define STOP_DISTANCE     18
#define CAUTION_DISTANCE  40
#define CLEAR_DISTANCE    45

#define CLIFF_EDGE_ACTIVE     GPIO_PIN_SET     // TCRT5000 edge level — FLIP if inverted

#define BRAKE_TIME   120
#define SCAN_SETTLE  280
#define TURN_TIME    450
#define BACK_TIME    520
#define RESUME_COOLDOWN 2000

// servo PWM: 1 MHz timebase, CCR == microseconds
#define SERVO_US_MIN  500
#define SERVO_US_MAX  2400

#define MOTOR_PWM_MAX (4200-1)

// ─── NEW: rear laser + encoder ───────────────────────────────────────────────
#define REAR_STOP_MM         150u   // reverse blocked below this (was IR flag). 150mm = 15cm
#define ENCODER_SLOTS_PER_REV 40u   // <-- SET to your slotted disc's actual slot count
#define ENCODER_EXTI_PIN     GPIO_PIN_0   // PA0

// ─── CAN ids ─────────────────────────────────────────────────────────────────
#define ID_CMD  0x100              // ESP -> Nucleo
#define ID_TLM  0x200              // Nucleo -> ESP (unchanged 8-byte frame)
#define ID_TLM2 0x201              // NEW Nucleo -> ESP : [rearL,rearH,spdL,spdH,valid,0,0,0]

// ─── public API ──────────────────────────────────────────────────────────────
void EVBot_Init(void);
void EVBot_StartTasks(void);

#endif // EVBOT_NODE_H
