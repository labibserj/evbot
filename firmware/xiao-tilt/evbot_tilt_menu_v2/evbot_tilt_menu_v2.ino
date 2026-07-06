/*
 * EV-Bot TILT CONTROLLER v2 — XIAO ESP32-C6 + MPU6050 + SH1106 OLED
 * Tilt drive + telemetry menu + REMOTE CONTROL screens (mode/speed/LED fx).
 * Author: Labib Serj
 *
 * CONTROLS:
 *   TAP  BTN_R / BTN_L        -> next / prev screen
 *   HOLD BTN_R / BTN_L        -> adjust what the CURRENT screen controls:
 *        RADAR/SPEED/REAR/TILT -> servo sweep right/left (as before)
 *        MODE                  -> step drive mode  (MANUAL/AUTO/TILT)
 *        SPEED SET             -> speed +/- 5 (auto-repeat)
 *        LED FX                -> step effect
 *   HOLD BTN_DEADMAN (GPIO20) -> drive (tilt). Release = stop.
 *
 * Requires the matching PKT_CTRL branch on the S3 (see chat).
 */

#include <esp_now.h>
#include <WiFi.h>
#include "esp_wifi.h"
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include <math.h>

// --- Pins ------------------------------------------------------------------
#define SDA_PIN     22
#define SCL_PIN     23
#define LED_PIN     15
#define LED_PIN1    2
#define BTN_DEADMAN 20
#define BTN_R       0
#define BTN_L       1

// --- Link ------------------------------------------------------------------
#define ESPNOW_CHANNEL 1
#define PKT_DRIVE      10
#define PKT_TLM        11
#define PKT_CTRL       12          // NEW: XIAO -> S3 settings
uint8_t s3MAC[] = {0x14, 0xC1, 0x9F, 0x38, 0xBB, 0x7C};

typedef struct __attribute__((packed)) {
  uint8_t type;
  int8_t  x, y;
  uint8_t deadman;
  uint8_t servo;
  uint8_t resume;
} DrivePacket;

typedef struct __attribute__((packed)) {
  uint8_t type;                    // = PKT_CTRL
  uint8_t field;                   // 0=mode 1=speed 2=fx
  int16_t value;
} CtrlPacket;

// --- Tilt tuning (SIGNS FLIPPED: x & y were reversed) ------------------------
#define TILT_DEADZONE_DEG 8.0f
#define TILT_RANGE_DEG    45.0f
#define PITCH_SIGN        -1       // was +1
#define ROLL_SIGN         -1       // was +1
#define SEND_MS           20

// --- LED proximity (cm) ------------------------------------------------------
#define LED_NEAR_CM   12
#define LED_FAR_CM    50

// --- Buttons -----------------------------------------------------------------
#define HOLD_MS        300
#define SERVO_STEP_MS  40
#define SERVO_STEP     2
#define SPEED_STEP_MS  150
#define SPEED_STEP     5

// --- Menu ---------------------------------------------------------------------
enum { SCR_RADAR = 0, SCR_RPM, SCR_REAR, SCR_TILT, SCR_MODE, SCR_SETSPD, SCR_FX, SCR_COUNT };
int screen = SCR_RADAR;

#define MAX_RPM      300
#define RADAR_MAX_CM 60
#define RADAR_NB     31
uint8_t radarDist[RADAR_NB];

#define WH SH110X_WHITE
#define BK SH110X_BLACK

const char* MODE_NAME[3] = { "MANUAL", "AUTO", "TILT" };
const char* FX_NAME[6]   = { "SOLID", "RAINBOW", "POLICE", "FADE", "BREATHE", "CENTER" };

Adafruit_SH1106G display(128, 64, &Wire, -1);

// --- MPU -----------------------------------------------------------------------
Adafruit_MPU6050 mpu;
bool  mpuReady = false;
float pitchOffset = 0, rollOffset = 0;
float fPitch = 0, fRoll = 0;

// --- Outgoing --------------------------------------------------------------------
DrivePacket pkt;
int  outX = 0, outY = 0;
int  servoAngle = 90;
bool deadman = false, prevDeadman = false;
bool peerOK = false;

// local mirrors of remote settings (sent to S3 on change)
int selMode  = 0;                 // 0 MANUAL 1 AUTO 2 TILT
int selSpeed = 45;                // 20..100
int selFx    = 0;                 // 0..5

// --- Incoming telemetry -------------------------------------------------------
volatile int  rDist   = 999;
volatile int  rState  = 9;
volatile bool rRear   = false;
volatile bool rCliff  = false;
volatile int  rServoEcho = 90;
volatile int  rRearMm = 0;
volatile int  rSpeed  = 0;
volatile unsigned long lastRx = 0;

unsigned long lastSend = 0, lastOLED = 0, lastLedBlink = 0;
bool ledBlinkOn = false;

const char* stateText(int s) {
  switch (s) {
    case 0: return "CLEAR";  case 1: return "CAUTION"; case 2: return "HALTED";
    case 3: return "AUTO";   case 4: return "REARSTOP"; default: return "NOLINK";
  }
}

// ── tilt ─────────────────────────────────────────────────────────────────────
int tiltToAxis(float deg) {
  float a = fabs(deg);
  if (a < TILT_DEADZONE_DEG) return 0;
  float d = a - TILT_DEADZONE_DEG, span = TILT_RANGE_DEG - TILT_DEADZONE_DEG;
  int v = (int)(d / span * 100.0f); if (v > 100) v = 100;
  return (deg < 0) ? -v : v;
}
void readTilt() {
  sensors_event_t a, g, temp; mpu.getEvent(&a, &g, &temp);
  float pitch = atan2(-a.acceleration.x,
                sqrtf(a.acceleration.y*a.acceleration.y + a.acceleration.z*a.acceleration.z)) * 180.0f/M_PI;
  float roll  = atan2(a.acceleration.y, a.acceleration.z) * 180.0f/M_PI;
  pitch -= pitchOffset; roll -= rollOffset;
  fPitch = fPitch*0.6f + pitch*0.4f;
  fRoll  = fRoll*0.6f  + roll*0.4f;
  outY = PITCH_SIGN * tiltToAxis(fPitch);
  outX = ROLL_SIGN  * tiltToAxis(fRoll);
}

// ── link ─────────────────────────────────────────────────────────────────────
void sendDrive() {
  pkt.type    = PKT_DRIVE;
  pkt.x       = (int8_t)(deadman ? outX : 0);
  pkt.y       = (int8_t)(deadman ? outY : 0);
  pkt.deadman = deadman ? 1 : 0;
  pkt.servo   = (uint8_t)servoAngle;
  pkt.resume  = (deadman && !prevDeadman) ? 1 : 0;
  prevDeadman = deadman;
  esp_now_send(s3MAC, (uint8_t*)&pkt, sizeof(pkt));
}
void sendCtrl(uint8_t field, int16_t value) {
  CtrlPacket c = { PKT_CTRL, field, value };
  esp_now_send(s3MAC, (uint8_t*)&c, sizeof(c));
}
void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len < 7 || data[0] != PKT_TLM) return;
  rDist      = data[1] | (data[2] << 8);
  rState     = data[3];
  rRear      = data[4];
  rCliff     = data[5];
  rServoEcho = data[6];
  if (len >= 11) {
    rRearMm = data[7] | (data[8] << 8);
    rSpeed  = data[9] | (data[10] << 8);
  }
  lastRx = millis();
}

// ── LED ──────────────────────────────────────────────────────────────────────
void updateLed() {
  bool linkUp = (millis() - lastRx < 600);
  int fcm = linkUp ? (int)rDist : 999;
  int rcm = (linkUp && rRearMm > 0 && rRearMm < 2000) ? rRearMm/10 : 999;
  int near = min(fcm, rcm);
  int c = constrain(near, LED_NEAR_CM, LED_FAR_CM);
  int bright = map(c, LED_NEAR_CM, LED_FAR_CM, 255, 0);
  bool alarm = linkUp && (rState == 2 || rRear);
  if (alarm) {
    if (millis() - lastLedBlink > 120) { lastLedBlink = millis(); ledBlinkOn = !ledBlinkOn; }
    analogWrite(LED_PIN, ledBlinkOn ? 255 : 0);
  } else {
    analogWrite(LED_PIN, bright);
  }
}

// ── OLED chrome ───────────────────────────────────────────────────────────────
bool linkUp() { return (millis() - lastRx < 600); }

void header(const char* title) {
  display.setTextSize(1); display.setTextColor(WH);
  display.setCursor(0, 0); display.print(title);
  char b[6]; sprintf(b, "%d/%d", screen + 1, SCR_COUNT);
  display.setCursor(98, 0); display.print(b);
  if (linkUp()) display.fillCircle(124, 3, 3, WH); else display.drawCircle(124, 3, 3, WH);
  display.drawLine(0, 10, 127, 10, WH);
}

// ── telemetry screens ─────────────────────────────────────────────────────────
void screenRadar() {
  header("RADAR");
  const int cx = 64, cy = 63, R = 46;
  display.drawCircle(cx, cy, 16, WH);
  display.drawCircle(cx, cy, 31, WH);
  display.drawCircle(cx, cy, R, WH);
  display.drawLine(cx - R, cy, cx + R, cy, WH);
  for (int i = 0; i < RADAR_NB; i++) {
    if (!radarDist[i]) continue;
    float th = (float)i / (RADAR_NB - 1) * M_PI;
    int r = map(radarDist[i], 0, RADAR_MAX_CM, 6, R);
    display.fillCircle(cx + (int)(cosf(th) * r), cy - (int)(sinf(th) * r), 1, WH);
  }
  float th = (float)servoAngle / 180.0f * M_PI;
  display.drawLine(cx, cy, cx + (int)(cosf(th) * R), cy - (int)(sinf(th) * R), WH);
  if (linkUp() && rDist > 0 && rDist < 999) {
    int r = map(constrain((int)rDist, 0, RADAR_MAX_CM), 0, RADAR_MAX_CM, 6, R);
    display.fillCircle(cx + (int)(cosf(th) * r), cy - (int)(sinf(th) * r), 2, WH);
    display.setCursor(0, 54); display.printf("%dcm", (int)rDist);
  } else {
    display.setCursor(0, 54); display.print("--");
  }
  display.setCursor(104, 54); display.printf("%d", servoAngle);
}

void screenRpm() {
  header("SPEED");
  int rpm = linkUp() ? (int)rSpeed : 0;
  char b[8]; sprintf(b, "%d", rpm);
  display.setTextSize(3);
  int w = strlen(b) * 18;
  display.setCursor(64 - w / 2, 20); display.print(b);
  display.setTextSize(1);
  display.setCursor(64 - 9, 44); display.print("RPM");
  int bw = map(constrain(rpm, 0, MAX_RPM), 0, MAX_RPM, 0, 116);
  display.drawRect(6, 54, 116, 8, WH);
  display.fillRect(6, 54, bw, 8, WH);
}

void screenRear() {
  header("REAR");
  bool valid = linkUp() && rRearMm > 0 && rRearMm < 2000;
  bool block = linkUp() && rRear;
  if (valid) {
    int cm = rRearMm / 10;
    char b[8]; sprintf(b, "%d", cm);
    display.setTextSize(3);
    int w = strlen(b) * 18;
    display.setCursor(64 - w / 2 - 12, 18); display.print(b);
    display.setTextSize(1); display.setCursor(64 + w / 2 - 6, 32); display.print("cm");
    int bw = map(constrain(cm, 5, 60), 5, 60, 116, 0);
    display.drawRect(6, 52, 116, 9, WH);
    display.fillRect(6, 52, bw, 9, WH);
  } else {
    display.setTextSize(2); display.setCursor(40, 26); display.print("-- --");
    display.setTextSize(1);
  }
  if (block) {
    display.fillRect(30, 40, 68, 10, WH);
    display.setTextColor(BK); display.setCursor(40, 41); display.print("BLOCK");
    display.setTextColor(WH);
  }
}

void screenTilt() {
  header("TILT");
  const int cx = 96, cy = 36, S = 22;
  display.drawRect(cx - S, cy - S, S * 2, S * 2, WH);
  display.drawLine(cx - S, cy, cx + S, cy, WH);
  display.drawLine(cx, cy - S, cx, cy + S, WH);
  int dx = constrain((int)(fRoll  / 45.0f * S), -S, S);
  int dy = constrain((int)(fPitch / 45.0f * S), -S, S);
  display.fillCircle(cx + dx, cy - dy, 3, WH);
  display.setCursor(0, 14); display.printf("P:%+d", (int)fPitch);
  display.setCursor(0, 26); display.printf("R:%+d", (int)fRoll);
  display.setCursor(0, 40); display.printf("X:%-4d", deadman ? outX : 0);
  display.setCursor(0, 52); display.printf("Y:%-4d", deadman ? outY : 0);
  if (deadman) { display.fillRect(60, 52, 24, 9, WH); display.setTextColor(BK);
                 display.setCursor(63, 53); display.print("DRV"); display.setTextColor(WH); }
}

// ── control screens (hold L/R adjusts) ────────────────────────────────────────
void screenMode() {
  header("MODE");
  for (int i = 0; i < 3; i++) {
    int y = 16 + i * 14;
    if (i == selMode) {
      display.fillRect(24, y - 1, 80, 11, WH);
      display.setTextColor(BK);
    }
    display.setCursor(40, y); display.print(MODE_NAME[i]);
    display.setTextColor(WH);
  }
  display.setCursor(6, 56); display.print("hold L/R = change");
}

void screenSetSpeed() {
  header("SET SPEED");
  char b[8]; sprintf(b, "%d%%", selSpeed);
  display.setTextSize(3);
  int w = strlen(b) * 18;
  display.setCursor(64 - w / 2, 18); display.print(b);
  display.setTextSize(1);
  int bw = map(selSpeed, 20, 100, 0, 116);
  display.drawRect(6, 44, 116, 8, WH);
  display.fillRect(6, 44, bw, 8, WH);
  display.setCursor(6, 56); display.print("hold L/R = -/+ 5");
}

void screenFx() {
  header("LED FX");
  for (int i = 0; i < 6; i++) {
    int col = i / 3, row = i % 3;
    int x = 8 + col * 62, y = 16 + row * 13;
    if (i == selFx) {
      display.fillRect(x - 2, y - 1, 58, 11, WH);
      display.setTextColor(BK);
    }
    display.setCursor(x, y); display.print(FX_NAME[i]);
    display.setTextColor(WH);
  }
  display.setCursor(6, 56); display.print("hold L/R = change");
}

void drawScreen() {
  display.clearDisplay();
  switch (screen) {
    case SCR_RADAR:  screenRadar();    break;
    case SCR_RPM:    screenRpm();      break;
    case SCR_REAR:   screenRear();     break;
    case SCR_TILT:   screenTilt();     break;
    case SCR_MODE:   screenMode();     break;
    case SCR_SETSPD: screenSetSpeed(); break;
    case SCR_FX:     screenFx();       break;
  }
  display.display();
}

// ── hold action: what a hold does depends on the current screen ──────────────
void holdAction(int dir, bool firstEdge, uint32_t now, uint32_t &tRepeat) {
  switch (screen) {
    case SCR_MODE:                                   // discrete: one step per hold
      if (firstEdge) {
        selMode = (selMode + (dir > 0 ? 1 : 2)) % 3;
        sendCtrl(0, selMode);
      }
      break;
    case SCR_SETSPD:                                 // continuous: auto-repeat
      if (firstEdge || now - tRepeat >= SPEED_STEP_MS) {
        tRepeat = now;
        selSpeed = constrain(selSpeed + dir * SPEED_STEP, 20, 100);
        sendCtrl(1, selSpeed);
      }
      break;
    case SCR_FX:                                     // discrete: one step per hold
      if (firstEdge) {
        selFx = (selFx + (dir > 0 ? 1 : 5)) % 6;
        sendCtrl(2, selFx);
      }
      break;
    default:                                         // telemetry screens: servo sweep
      if (firstEdge || now - tRepeat >= SERVO_STEP_MS) {
        tRepeat = now;
        servoAngle = constrain(servoAngle + dir * SERVO_STEP, 0, 180);
      }
      break;
  }
}

// ── buttons: tap = navigate, hold = holdAction ───────────────────────────────
struct Btn { uint8_t pin; bool down; uint32_t tDown, tRepeat; bool held; };
Btn btns[2] = {
  { BTN_R, false, 0, 0, false },   // 0 = right (+1)
  { BTN_L, false, 0, 0, false }    // 1 = left  (-1)
};

int serviceButton(int idx, int dir) {
  Btn &b = btns[idx];
  bool pressed = (digitalRead(b.pin) == LOW);
  int tap = 0;
  uint32_t now = millis();
  if (pressed && !b.down) { b.down = true; b.tDown = now; b.tRepeat = now; b.held = false; }
  else if (pressed && b.down) {
    if (now - b.tDown >= HOLD_MS) {
      bool firstEdge = !b.held;
      b.held = true;
      holdAction(dir, firstEdge, now, b.tRepeat);
    }
  } else if (!pressed && b.down) {
    b.down = false;
    if (!b.held) tap = dir;
  }
  return tap;
}

void setup() {
  Serial.begin(115200); delay(600);
  Serial.println("\nEV-Bot TILT + MENU v2 (XIAO-C6)");

  pinMode(LED_PIN, OUTPUT); pinMode(LED_PIN1, OUTPUT);
  pinMode(BTN_DEADMAN, INPUT_PULLUP);
  pinMode(BTN_R, INPUT_PULLUP); pinMode(BTN_L, INPUT_PULLUP);
  digitalWrite(LED_PIN1, LOW);

  Wire.begin(SDA_PIN, SCL_PIN);
  if (!display.begin(0x3C, true)) Serial.println("SH1106 init failed");
  else { display.clearDisplay(); display.setTextSize(1); display.setTextColor(WH);
         display.setCursor(0, 0); display.println("EV-Bot TILT v2");
         display.println("menu ready..."); display.display(); }

  if (!mpu.begin()) Serial.println("MPU6050 not found!");
  else {
    mpuReady = true;
    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    delay(1500);
    float sp = 0, sr = 0;
    for (int i = 0; i < 60; i++) {
      sensors_event_t a, g, temp; mpu.getEvent(&a, &g, &temp);
      sp += atan2(-a.acceleration.x, sqrtf(a.acceleration.y*a.acceleration.y + a.acceleration.z*a.acceleration.z))*180.0f/M_PI;
      sr += atan2(a.acceleration.y, a.acceleration.z)*180.0f/M_PI;
      delay(15);
    }
    pitchOffset = sp/60.0f; rollOffset = sr/60.0f; fPitch = fRoll = 0;
  }

  WiFi.mode(WIFI_STA); WiFi.disconnect(); delay(100);
  esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) Serial.println("ESP-NOW init failed!");
  else {
    esp_now_register_recv_cb(onRecv);
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, s3MAC, 6);
    peer.channel = ESPNOW_CHANNEL; peer.ifidx = WIFI_IF_STA; peer.encrypt = false;
    if (esp_now_add_peer(&peer) == ESP_OK) { peerOK = true; Serial.println("Peer ready"); }
  }
}

void loop() {
  deadman = (digitalRead(BTN_DEADMAN) == LOW);
  digitalWrite(LED_PIN1, deadman ? HIGH : LOW);

  int tapR = serviceButton(0, +1);
  int tapL = serviceButton(1, -1);
  if (tapR > 0) screen = (screen + 1) % SCR_COUNT;
  if (tapL < 0) screen = (screen + SCR_COUNT - 1) % SCR_COUNT;

  if (mpuReady) readTilt();

  if (linkUp() && rDist > 0 && rDist < 999) {
    int b = map(constrain(servoAngle, 0, 180), 0, 180, 0, RADAR_NB - 1);
    radarDist[b] = (uint8_t)min((int)rDist, RADAR_MAX_CM);
  }

  if (millis() - lastSend >= SEND_MS) { lastSend = millis(); sendDrive(); }
  updateLed();
  if (millis() - lastOLED >= 80) { lastOLED = millis(); drawScreen(); }
}
