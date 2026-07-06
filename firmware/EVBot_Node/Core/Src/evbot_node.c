/*
 * evbot_node.c — EV-Bot Nucleo F446RE application
 * Author: Labib Serj
 *
 * Tasks (FreeRTOS):
 *   ComTask     — owns the MCP2515 SPI. Parses 0x100, sends 0x200 + 0x201 telemetry.
 *   ControlTask — manual drive OR autonomous FSM; drives motors + servo.
 *   SensorTask  — HC-SR04 (front) + VL53L0X (rear laser) + cliff IR + wheel encoder.
 *
 * CHANGES vs original:
 *   - rear IR (PC6) removed; rear obstacle flag now from VL53L0X laser.
 *   - wheel encoder pulses counted via EXTI on PA0.
 *   - new 0x201 frame: rear distance (mm) + wheel speed (rpm).
 *   VL53L0X is touched ONLY by SensorTask (like MCP2515 is ComTask-only) -> no I2C mutex.
 */
#include "main.h"
#include "evbot_node.h"
#include "mcp2515.h"
#include "vl53l0x_wrapper.h"      // NEW
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"

/* ── EXTERN HANDLES ───────────────────────────────────────────────────────── */
extern SPI_HandleTypeDef hspi1;     // MCP2515 SPI
extern TIM_HandleTypeDef htim1;     // TB6612 PWM: CH1=PWMA, CH2=PWMB
extern TIM_HandleTypeDef htim3;     // servo PWM: CH3
extern TIM_HandleTypeDef htim2;     // 1 MHz free-running us-counter (HC-SR04)

#define HSPI_CAN     (&hspi1)
#define TIM_MOTOR    (&htim1)
#define CH_PWMA      TIM_CHANNEL_1
#define CH_PWMB      TIM_CHANNEL_2
#define TIM_SERVO    (&htim3)
#define CH_SERVO     TIM_CHANNEL_3
#define TIM_US       (&htim2)

/* ── PIN MAP (from CubeMX main.h labels) ──────────────────────────────────────
 *  AIN1 PC0, AIN2 PC1, BIN1 PC2, BIN2 PC3, STBY PC4, TRIG PC5, CLIFF_IR PC7,
 *  ECHO PA10, CAN_CS PB6.  REAR_IR (PC6) is NO LONGER USED (laser replaces it).
 *  NEW: encoder D0 -> PA0 (EXTI0);  VL53L0X -> I2C1 SCL PB8 / SDA PB9. */
#define CAN_CS_PORT   CAN_CS_GPIO_Port
#define CAN_CS_PIN    CAN_CS_Pin

#define AIN1_PORT AIN1_GPIO_Port
#define AIN1_PIN  AIN1_Pin
#define AIN2_PORT AIN2_GPIO_Port
#define AIN2_PIN  AIN2_Pin
#define BIN1_PORT BIN1_GPIO_Port
#define BIN1_PIN  BIN1_Pin
#define BIN2_PORT BIN2_GPIO_Port
#define BIN2_PIN  BIN2_Pin
#define STBY_PORT STBY_GPIO_Port
#define STBY_PIN  STBY_Pin

#define TRIG_PORT TRIG_GPIO_Port
#define TRIG_PIN  TRIG_Pin
#define ECHO_PORT ECHO_GPIO_Port
#define ECHO_PIN  ECHO_Pin

#define CLIFF_IR_PORT CLIFF_IR_GPIO_Port
#define CLIFF_IR_PIN  CLIFF_IR_Pin

/* ── SHARED STATE ─────────────────────────────────────────────────────────── */
typedef enum { MODE_MANUAL = 0, MODE_AUTO = 1 } DriveMode;

typedef struct {
  DriveMode mode;
  int8_t x, y;
  uint8_t servo;
  uint8_t estop;
  uint8_t resumePulse;
  uint8_t speed;
} Command;

typedef struct {
  uint16_t dist;        // cm (front, HC-SR04)
  uint8_t  rear;        // 0/1  (NOW laser-derived)
  uint8_t  cliff;       // 0/1
  uint16_t rearMm;      // NEW: rear laser distance, mm
  uint8_t  rearValid;   // NEW: laser reading valid
  uint16_t speedRpm;    // NEW: wheel speed
} Sensors;

typedef struct {
  uint16_t dist;
  uint8_t  rear, cliff, servoEcho, state;
  int8_t   L, R;
  uint16_t rearMm;      // NEW
  uint8_t  rearValid;   // NEW
  uint16_t speedRpm;    // NEW
} Telemetry;

static volatile Command   g_cmd = { MODE_MANUAL, 0, 0, 90, 0, 0, 45 };
static volatile Sensors   g_sens = { 999, 0, 0, 8190, 0, 0 };
static volatile Telemetry g_tlm  = { 999, 0, 0, 90, 0, 0, 0, 8190, 0, 0 };

#define ENTER() taskENTER_CRITICAL()
#define EXIT()  taskEXIT_CRITICAL()

/* ── NEW: wheel encoder edge counter (EXTI0 / PA0) ────────────────────────────
 * If you already define HAL_GPIO_EXTI_Callback elsewhere, MERGE the PA0 branch
 * below into that one callback instead of duplicating it. */
#define ENCODER_MIN_PULSE_US 3000
static volatile uint32_t s_lastEdgeUs = 0;
static volatile uint32_t s_encCount = 0;
volatile uint32_t enc_total = 0;          // <-- ADD, never reset
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if (GPIO_Pin == ENCODER_EXTI_PIN) {
    uint32_t now = __HAL_TIM_GET_COUNTER(TIM_US);
    if ((uint32_t)(now - s_lastEdgeUs) < ENCODER_MIN_PULSE_US) return;  // chatter
    s_lastEdgeUs = now;
    s_encCount++;
    enc_total++;
  }
}
/* ── HARDWARE PRIMITIVES ──────────────────────────────────────────────────── */
static void us_delay(uint32_t us) {
  uint32_t start = __HAL_TIM_GET_COUNTER(TIM_US);
  while ((uint32_t)(__HAL_TIM_GET_COUNTER(TIM_US) - start) < us) { }
}

static void motorA(int speed) {
  if (speed > 0)      { HAL_GPIO_WritePin(AIN1_PORT,AIN1_PIN,1); HAL_GPIO_WritePin(AIN2_PORT,AIN2_PIN,0); }
  else if (speed < 0) { HAL_GPIO_WritePin(AIN1_PORT,AIN1_PIN,0); HAL_GPIO_WritePin(AIN2_PORT,AIN2_PIN,1); speed = -speed; }
  else                { HAL_GPIO_WritePin(AIN1_PORT,AIN1_PIN,0); HAL_GPIO_WritePin(AIN2_PORT,AIN2_PIN,0); }
  if (speed > 255) speed = 255;
  __HAL_TIM_SET_COMPARE(TIM_MOTOR, CH_PWMA, (uint32_t)speed * MOTOR_PWM_MAX / 255);
}
static void motorB(int speed) {
  if (speed > 0)      { HAL_GPIO_WritePin(BIN1_PORT,BIN1_PIN,1); HAL_GPIO_WritePin(BIN2_PORT,BIN2_PIN,0); }
  else if (speed < 0) { HAL_GPIO_WritePin(BIN1_PORT,BIN1_PIN,0); HAL_GPIO_WritePin(BIN2_PORT,BIN2_PIN,1); speed = -speed; }
  else                { HAL_GPIO_WritePin(BIN1_PORT,BIN1_PIN,0); HAL_GPIO_WritePin(BIN2_PORT,BIN2_PIN,0); }
  if (speed > 255) speed = 255;
  __HAL_TIM_SET_COMPARE(TIM_MOTOR, CH_PWMB, (uint32_t)speed * MOTOR_PWM_MAX / 255);
}
static int8_t g_lastL = 0, g_lastR = 0;
static void applyMotion(int x, int y) {
  int l = (-y - x) * 255 / 100; if (l > 255) l = 255; if (l < -255) l = -255;
  int r = (-y + x) * 255 / 100; if (r > 255) r = 255; if (r < -255) r = -255;
  motorA(l); motorB(r);
  g_lastL = (int8_t)((-y - x) < -100 ? -100 : ((-y - x) > 100 ? 100 : (-y - x)));
  g_lastR = (int8_t)((-y + x) < -100 ? -100 : ((-y + x) > 100 ? 100 : (-y + x)));
}
static void stopMotors(void) { motorA(0); motorB(0); g_lastL = 0; g_lastR = 0; }

static uint8_t g_servoAngle = 90;
static void servoWrite(uint8_t angle) {
  if (angle > 180) angle = 180;
  g_servoAngle = angle;
  uint32_t us = SERVO_US_MIN + (uint32_t)(SERVO_US_MAX - SERVO_US_MIN) * angle / 180;
  __HAL_TIM_SET_COMPARE(TIM_SERVO, CH_SERVO, us);
}

static uint16_t hcsr04_cm(void) {
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, 0); us_delay(2);
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, 1); us_delay(10);
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, 0);

  uint32_t t0 = __HAL_TIM_GET_COUNTER(TIM_US);
  while (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == 0)
    if ((uint32_t)(__HAL_TIM_GET_COUNTER(TIM_US) - t0) > 30000) return 999;
  uint32_t rise = __HAL_TIM_GET_COUNTER(TIM_US);
  while (HAL_GPIO_ReadPin(ECHO_PORT, ECHO_PIN) == 1)
    if ((uint32_t)(__HAL_TIM_GET_COUNTER(TIM_US) - rise) > 30000) return 999;
  uint32_t width = __HAL_TIM_GET_COUNTER(TIM_US) - rise;
  uint16_t cm = (uint16_t)(width * 0.0343f / 2.0f);
  return (cm == 0 || cm > 999) ? 999 : cm;
}
static uint8_t cliffRaw(void) { return HAL_GPIO_ReadPin(CLIFF_IR_PORT, CLIFF_IR_PIN) == CLIFF_EDGE_ACTIVE; }

static int stopThresholdCm(int spd) {
  if (spd < 0) spd = 0; if (spd > 100) spd = 100;
  return STOP_MIN_CM + (long)(STOP_MAX_CM - STOP_MIN_CM) * spd * spd / 10000L;
}

/* ── AUTONOMOUS FSM (unchanged — rear flag is now laser-derived) ──────────── */
typedef enum { A_IDLE, A_FORWARD, A_BRAKE, A_SCAN_L, A_SCAN_R, A_DECIDE, A_TURN, A_BACK } AutoState;
static AutoState autoState = A_IDLE;
static uint32_t  autoTimer = 0;
static int distLeft = 999, distRight = 999;
static int turnDir = 1, stuckCount = 0;

static void autoReset(void) { autoState = A_IDLE; stuckCount = 0; }

static void runAuto(uint16_t dist, uint8_t rear, uint8_t cliff, int autoSpeed) {
  if (cliff) { stopMotors(); servoWrite(90); if (stuckCount < 5) stuckCount++;
               autoState = A_BACK; autoTimer = HAL_GetTick(); return; }

  switch (autoState) {
    case A_IDLE: autoState = A_FORWARD; autoTimer = HAL_GetTick(); break;
    case A_FORWARD: {
      int spd = (dist < CLEAR_DISTANCE) ? (autoSpeed * 3) / 5 : autoSpeed;
      int brakeAt = stopThresholdCm(spd) + STOP_MARGIN_CM;
      if (dist < brakeAt) { stopMotors(); autoState = A_BRAKE; autoTimer = HAL_GetTick(); }
      else applyMotion(0, spd);
      break;
    }
    case A_BRAKE:
      stopMotors();
      if (HAL_GetTick() - autoTimer > BRAKE_TIME) { servoWrite(150); autoState = A_SCAN_L; autoTimer = HAL_GetTick(); }
      break;
    case A_SCAN_L:
      if (HAL_GetTick() - autoTimer > SCAN_SETTLE) { distLeft = hcsr04_cm(); servoWrite(30); autoState = A_SCAN_R; autoTimer = HAL_GetTick(); }
      break;
    case A_SCAN_R:
      if (HAL_GetTick() - autoTimer > SCAN_SETTLE) { distRight = hcsr04_cm(); servoWrite(90); autoState = A_DECIDE; autoTimer = HAL_GetTick(); }
      break;
    case A_DECIDE:
      if (HAL_GetTick() - autoTimer > SCAN_SETTLE) {
        if (distLeft < STOP_DISTANCE + 6 && distRight < STOP_DISTANCE + 6) {
          if (stuckCount < 5) stuckCount++; autoState = A_BACK; autoTimer = HAL_GetTick();
        } else { turnDir = (distLeft > distRight) ? -1 : +1; autoState = A_TURN; autoTimer = HAL_GetTick(); }
      }
      break;
    case A_TURN: {
      applyMotion(turnDir * 70, 0);
      uint32_t tt = TURN_TIME + (uint32_t)stuckCount * 200;
      if (HAL_GetTick() - autoTimer > tt) {
        stopMotors(); autoState = A_FORWARD; autoTimer = HAL_GetTick();
        if (dist > CLEAR_DISTANCE) stuckCount = 0;
      }
      break;
    }
    case A_BACK:
      if (rear) applyMotion(80, 0);                 // laser says obstacle behind -> pivot
      else      applyMotion(0, -autoSpeed);
      if (HAL_GetTick() - autoTimer > BACK_TIME) {
        stopMotors(); turnDir = (distLeft >= distRight) ? -1 : +1;
        autoState = A_TURN; autoTimer = HAL_GetTick();
      }
      break;
  }
}

/* ── TASKS ────────────────────────────────────────────────────────────────── */

// SensorTask — HC-SR04 front + VL53L0X rear + cliff + encoder speed
static void SensorTask(void *arg) {
  (void)arg;
  uint32_t lastTick = HAL_GetTick();
  uint16_t rmm = 8190; uint8_t rvalid = 0;      // persist last laser reading

  for (;;) {
    uint16_t d = hcsr04_cm();                    // front (cm)
    uint8_t  c = cliffRaw();

    // rear laser (continuous ranging: take latest ready sample)
    uint16_t mm; bool ok;
    if (VL53_ReadDistance(&mm, &ok)) { rmm = mm; rvalid = ok ? 1 : 0; }
    uint8_t rearFlag = (rvalid && rmm < REAR_STOP_MM) ? 1 : 0;

    // wheel speed from EXTI edge count over actual elapsed time
    // in SensorTask, replace the per-cycle speed block:
    static uint16_t rpm = 0;                 // <-- ADD: holds value between recomputes
    static uint32_t accPulses = 0, accMs = 0;
    uint32_t now = HAL_GetTick();
    uint32_t dt  = now - lastTick; if (dt == 0) dt = 1; lastTick = now;
    uint32_t pulses;
    __disable_irq(); pulses = s_encCount; s_encCount = 0; __enable_irq();

    accPulses += pulses; accMs += dt;
    if (accMs >= 250) {                                  // recompute ~4x/sec
      rpm = (uint16_t)(((float)accPulses / ENCODER_SLOTS_PER_REV) * (60000.0f / accMs) + 0.5f);
      accPulses = 0; accMs = 0;
    }
    // (publish the last computed rpm every cycle as before)

    ENTER();
    g_sens.dist = d; g_sens.cliff = c;
    g_sens.rear = rearFlag; g_sens.rearMm = rmm; g_sens.rearValid = rvalid;
    g_sens.speedRpm = rpm;
    EXIT();

    vTaskDelay(pdMS_TO_TICKS(25));
  }
}

// ControlTask — manual/FSM, motors + servo, build telemetry
static void ControlTask(void *arg) {
  (void)arg;
  static uint8_t  sensorLatch = 0;
  static uint32_t resumeTime  = 0;
  for (;;) {
    Command cmd; Sensors s;
    ENTER(); cmd = *(Command*)&g_cmd; s = *(Sensors*)&g_sens; EXIT();

    if (cmd.resumePulse) { sensorLatch = 0; resumeTime = HAL_GetTick();
                           ENTER(); g_cmd.resumePulse = 0; EXIT(); }

    int state;
    uint8_t halted = cmd.estop || sensorLatch;

    if (halted) {
      stopMotors();
      state = 2;
      if (cmd.mode == MODE_AUTO) autoReset();
    } else if (cmd.mode == MODE_AUTO) {
      runAuto(s.dist, s.rear, s.cliff, cmd.speed);
      state = 3;
    } else {
      int sp = cmd.speed; if (sp < 20) sp = 20; if (sp > 100) sp = 100;
      int fwd = (cmd.y > 0) ? cmd.y * sp / 100 : 0;
      uint8_t frontStop = (fwd > 0) && (s.dist < stopThresholdCm(fwd) + STOP_MARGIN_CM);
      if ((frontStop || s.cliff) && (HAL_GetTick() - resumeTime > RESUME_COOLDOWN)) {
        sensorLatch = 1; stopMotors(); state = 2;
      } else {
        int x = cmd.x * sp / 100;
        int y = cmd.y * sp / 100;
        if (s.rear && y < 0) y = 0;                 // rear (laser) block: no reverse
        applyMotion(x, y);
        if (s.dist < CAUTION_DISTANCE || s.cliff) state = 1; else state = 0;
      }
    }

    ENTER();
    g_tlm.dist = s.dist; g_tlm.rear = s.rear; g_tlm.cliff = s.cliff;
    g_tlm.servoEcho = g_servoAngle; g_tlm.state = (uint8_t)state;
    g_tlm.L = g_lastL; g_tlm.R = g_lastR;
    g_tlm.rearMm = s.rearMm; g_tlm.rearValid = s.rearValid; g_tlm.speedRpm = s.speedRpm;  // NEW
    EXIT();

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ComTask — MCP2515 owner. Parse 0x100, send 0x200 + 0x201.
static void ComTask(void *arg) {
  (void)arg;
  uint32_t lastTx = 0;
  for (;;) {
    uint32_t id; uint8_t buf[8], len;
    while (MCP2515_Recv(&id, buf, &len)) {
      if (id == ID_CMD && len >= 8) {
        ENTER();
        g_cmd.mode  = (buf[0] ? MODE_AUTO : MODE_MANUAL);
        g_cmd.x     = (int8_t)buf[1];
        g_cmd.y     = (int8_t)buf[2];
        g_cmd.servo = buf[3];
        g_cmd.estop = (buf[4] & 0x01) ? 1 : 0;
        if (buf[4] & 0x02) g_cmd.resumePulse = 1;
        g_cmd.speed = buf[5];
        EXIT();
        if (!buf[0]) servoWrite(buf[3]);
      }
    }

    if (HAL_GetTick() - lastTx >= 50) {           // 20 Hz
      lastTx = HAL_GetTick();
      Telemetry t; ENTER(); t = *(Telemetry*)&g_tlm; EXIT();

      // 0x200 — unchanged 8-byte frame
      uint8_t d[8];
      d[0] = (uint8_t)(t.dist & 0xFF);
      d[1] = (uint8_t)(t.dist >> 8);
      d[2] = t.rear; d[3] = t.cliff;
      d[4] = t.servoEcho; d[5] = t.state;
      d[6] = (uint8_t)t.L; d[7] = (uint8_t)t.R;
      MCP2515_Send(ID_TLM, d, 8);

      // 0x201 — NEW: rear distance (mm) + speed (rpm) + valid
      uint8_t d2[8];
      d2[0] = (uint8_t)(t.rearMm & 0xFF);
      d2[1] = (uint8_t)(t.rearMm >> 8);
      d2[2] = (uint8_t)(t.speedRpm & 0xFF);
      d2[3] = (uint8_t)(t.speedRpm >> 8);
      d2[4] = t.rearValid;
      d2[5] = 0; d2[6] = 0; d2[7] = 0;
      MCP2515_Send(ID_TLM2, d2, 8);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

/* ── INIT + TASK CREATION ─────────────────────────────────────────────────── */
void EVBot_Init(void) {
  HAL_TIM_PWM_Start(TIM_MOTOR, CH_PWMA);
  HAL_TIM_PWM_Start(TIM_MOTOR, CH_PWMB);
  HAL_TIM_PWM_Start(TIM_SERVO, CH_SERVO);
  HAL_TIM_Base_Start(TIM_US);

  HAL_GPIO_WritePin(STBY_PORT, STBY_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(TRIG_PORT, TRIG_PIN, GPIO_PIN_RESET);

  stopMotors();
  servoWrite(90);

  if (MCP2515_Init(HSPI_CAN, CAN_CS_PORT, CAN_CS_PIN) != HAL_OK) {
    // CAN init failed — check CS pin / crystal define
  }

  // NEW: bring up rear laser (continuous ranging). If it fails, rearValid stays 0
  // and the bot still runs (reverse simply won't be laser-blocked).
  VL53_Init();
}

void EVBot_StartTasks(void) {
  xTaskCreate(SensorTask,  "sensor",  384, NULL, 2, NULL);   // +stack for VL53L0X API
  xTaskCreate(ControlTask, "control", 384, NULL, 3, NULL);
  xTaskCreate(ComTask,     "com",     384, NULL, 4, NULL);
}
