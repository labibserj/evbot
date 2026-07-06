/*
 * EV-Bot BRAIN — ESP32-S3-DevKitC-1-N8R8  (WiFi UI + LEDs + CAN bridge + ESP-NOW tilt)
 * Browser/UI + RGB effects + MCP2515 CAN bridge to the Nucleo, PLUS a TILT mode
 * driven by a XIAO-C6 + MPU6050 over ESP-NOW (hold-to-drive deadman).
 * Author: Labib Serj
 *
 * MODES (S3-local): 0 MANUAL (browser joystick) | 1 AUTO (Nucleo FSM) | 2 TILT (XIAO).
 *   TILT sends MANUAL over CAN (mode byte 0) so the Nucleo does manual drive +
 *   obstacle-stop on the tilt x/y. Nucleo firmware is UNCHANGED.
 *
 * ESP-NOW: S3 runs AP_STA, AP pinned to CHANNEL 1. XIAO sends DrivePacket to the
 *   S3 STA MAC on channel 1. (STA MAC printed at boot.)
 *
 * CAN PROTOCOL (500 kbps, std 11-bit IDs):
 *   0x100 ESP->Nucleo @50Hz : [mode, x, y, servo, flags(b0=estop,b1=resume), speed, 0, 0]
 *   0x200 Nucleo->ESP @20Hz : [distL, distH, rear, cliff, servo, state, L, R]
 *
 * LIBRARY: coryjfowler/MCP_CAN_lib ("mcp_can")
 */

#include <WiFi.h>
#include <esp_now.h>
#include "esp_wifi.h"
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Adafruit_NeoPixel.h>
#include <ElegantOTA.h>
#include <SPI.h>
#include <mcp_can.h>
#include <math.h>

// --- CAN config -------------------------------------------------------------
#define CAN_SCK   12
#define CAN_MOSI  11
#define CAN_MISO  13
#define CAN_CS    10
#define CAN_CRYSTAL  MCP_8MHZ
#define ID_CMD    0x100
#define ID_TLM    0x200
#define ID_TLM2   0x201
MCP_CAN CAN(CAN_CS);
bool canOK = false;

// --- ESP-NOW ----------------------------------------------------------------
#define ESPNOW_CHANNEL 1
#define PKT_DRIVE      10               // XIAO -> S3 tilt drive
typedef struct __attribute__((packed)) {
  uint8_t type;                          // = PKT_DRIVE
  int8_t  x;                             // turn  -100..100
  int8_t  y;                             // fwd   -100..100
  uint8_t deadman;                       // 1 = hold-to-drive pressed
  uint8_t servo;                         // 0..180 scanner angle (XIAO buttons)
  uint8_t resume;                        // one-shot: 1 on deadman press edge
} DrivePacket;

#define PKT_TLM 11                        // S3 -> XIAO telemetry back-channel
typedef struct __attribute__((packed)) {
  uint8_t type;                          // = PKT_TLM
  uint8_t distLo, distHi;                // front distance cm (int16)
  uint8_t state;                         // rxState
  uint8_t rear, cliff;                   // flags
  uint8_t servo;                         // servo echo
  uint8_t rearLo, rearHi;   // NEW rear mm
  uint8_t spdLo,  spdHi;    // NEW speed rpm
} TlmPacket;

#define PKT_CTRL 12                       // XIAO -> S3 settings
typedef struct __attribute__((packed)) {
  uint8_t type;                            // = PKT_CTRL
  uint8_t field;                           // 0=mode 1=speed 2=fx
  int16_t value;
} CtrlPacket;

volatile int  tiltX = 0, tiltY = 0;
volatile int  tiltServo = 90;
volatile bool tiltDeadman = false;
volatile unsigned long lastTilt = 0;
uint8_t  xiaoMAC[6];
bool     xiaoPeerKnown = false;
unsigned long lastTlmTx = 0;

// --- WiFi AP ----------------------------------------------------------------
const char* AP_SSID     = "EV-Bot";
const char* AP_PASSWORD = "evbot123";

// --- LED pins ---------------------------------------------------------------
#define ONBOARD_PIN   48
#define ONBOARD_COUNT 1
#define RGB_R_PIN 18
#define RGB_G_PIN 8
#define RGB_B_PIN 21
#define RGB_COMMON_ANODE 0
#define STRIP_PIN 38
#define STRIP_COUNT 7

#define CAUTION_DISTANCE 40
#define STOP_DISTANCE    18
#define CLEAR_DISTANCE   45

#define LED_TICK_MS 33
#define BRI_MAX 200

// --- Globals ----------------------------------------------------------------
AsyncWebServer server(80);
AsyncWebSocket  ws("/ws");
Adafruit_NeoPixel onboard(ONBOARD_COUNT, ONBOARD_PIN, NEO_GRB + NEO_KHZ800);
Adafruit_NeoPixel strip(STRIP_COUNT,     STRIP_PIN,   NEO_GRB + NEO_KHZ800);

// 0 = manual, 1 = auto, 2 = tilt  (S3-local control mode)
volatile int  uiMode = 0;

// command state (ESP -> Nucleo)
volatile int  cmdX = 0, cmdY = 0;
volatile int  cmdServo = 90;
volatile int  cmdSpeed = 45;
volatile bool cmdEstop = false;
volatile bool resumePulse = false;

// telemetry state (Nucleo -> ESP)
volatile int  currentDistance = 999;
volatile bool rearBlocked = false;
volatile bool cliffEdge   = false;
volatile int  servoAngle  = 90;
volatile int  rxState     = 0;
volatile int  lastL = 0, lastR = 0;
unsigned long  lastTlm = 0;
volatile int  rearMm    = 0;
volatile int  speedRpm  = 0;
volatile bool rearValid = false;

unsigned long lastCmdSend = 0;
unsigned long lastBroadcast = 0;

// LED control
volatile uint8_t fxMode = 0;
volatile uint8_t baseR = 0, baseG = 229, baseB = 255;
volatile uint8_t ledBri = 60;
unsigned long lastLed = 0;
uint16_t fxStep = 0;

volatile bool otaInProgress = false;
unsigned long otaProgressMs = 0;

// --- Control Page HTML ------------------------------------------------------
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0, user-scalable=no">
<title>EV-Bot Control</title>
<style>
  :root { --cy:#00e5ff; --rd:#ff3d3d; --am:#ffb000; --gn:#27e07a; --bg:#0d0d0d; --pan:#111; --bd:#222; }
  * { box-sizing:border-box; margin:0; padding:0; }
  body { background:var(--bg); color:#e0e0e0; font-family:'Courier New',monospace;
    display:flex; flex-direction:column; align-items:center; min-height:100vh;
    padding:18px; user-select:none; -webkit-tap-highlight-color:transparent; }
  header { text-align:center; padding:6px 0 4px; }
  header h1 { font-size:1.5rem; letter-spacing:5px; color:var(--cy); text-transform:uppercase; }
  header p  { font-size:.65rem; color:#555; margin-top:3px; letter-spacing:3px; }
  .row { display:flex; align-items:center; gap:8px; margin:12px 0; }
  #dot { width:9px; height:9px; border-radius:50%; background:var(--rd); box-shadow:0 0 8px var(--rd); transition:.3s; }
  #dot.on { background:var(--cy); box-shadow:0 0 12px var(--cy); }
  #conn { font-size:.7rem; letter-spacing:1px; color:#888; }
  #pill { margin-left:auto; font-size:.62rem; letter-spacing:2px; padding:4px 12px; border-radius:20px;
    border:1px solid var(--bd); color:#888; text-transform:uppercase; transition:.25s; }
  .seg { display:flex; width:100%; max-width:360px; border:1px solid var(--bd); border-radius:10px; overflow:hidden; margin-bottom:12px; }
  .seg button { flex:1; padding:12px 4px; background:transparent; border:0; color:#666;
    font-family:inherit; font-size:.72rem; letter-spacing:2px; cursor:pointer; transition:.2s; }
  .seg button.act { background:var(--cy); color:#04222a; font-weight:bold; }
  #act { width:100%; max-width:360px; padding:15px; margin:2px 0 14px; background:transparent;
    border:2px solid var(--rd); border-radius:8px; color:var(--rd); font-family:inherit;
    font-size:.9rem; letter-spacing:3px; cursor:pointer; text-transform:uppercase; transition:.2s; }
  #act:active { background:#ff3d3d22; }
  #act.resume { border-color:var(--gn); color:var(--gn); animation:pulse 1s infinite; }
  @keyframes pulse { 0%,100%{box-shadow:0 0 0 rgba(39,224,122,0);} 50%{box-shadow:0 0 18px rgba(39,224,122,.6);} }
  .tel { display:grid; grid-template-columns:repeat(3,1fr); gap:8px; width:100%; max-width:360px; margin-bottom:18px; }
  .box { background:var(--pan); border:1px solid var(--bd); border-radius:8px; padding:9px 4px; text-align:center; }
  .box .l { font-size:.55rem; color:#555; letter-spacing:1px; }
  .box .v { font-size:1.05rem; color:var(--cy); margin-top:2px; }
  #zone { width:210px; height:210px; background:var(--pan); border:2px solid #1a1a1a; border-radius:50%;
    position:relative; margin:0 auto 10px; touch-action:none; transition:opacity .25s; }
  #zone::before,#zone::after { content:''; position:absolute; background:#1c1c1c; }
  #zone::before { width:1px; height:100%; left:50%; top:0; }
  #zone::after  { height:1px; width:100%; top:50%; left:0; }
  #zone.locked { opacity:.3; pointer-events:none; }
  #zone .auto-tag { position:absolute; inset:0; display:none; align-items:center; justify-content:center;
    font-size:.8rem; letter-spacing:4px; color:var(--cy); }
  #zone.locked .auto-tag { display:flex; }
  #knob { width:66px; height:66px; background:radial-gradient(circle at 35% 35%,var(--cy),#0077aa);
    border-radius:50%; position:absolute; top:50%; left:50%; transform:translate(-50%,-50%);
    box-shadow:0 0 18px rgba(0,229,255,.4); transition:box-shadow .15s; z-index:2; }
  #knob.act { box-shadow:0 0 28px rgba(0,229,255,.7); }
  .sl { width:100%; max-width:360px; margin:12px 0; }
  .sl .lab { font-size:.65rem; letter-spacing:2px; color:#555; display:flex; justify-content:space-between; margin-bottom:6px; }
  input[type=range]{ width:100%; accent-color:var(--cy); }
  .manual-only.hide { opacity:.3; pointer-events:none; }
  .panel { width:100%; max-width:360px; border:1px solid var(--bd); border-radius:10px; padding:12px; margin:6px 0 4px; }
  .panel .hd { font-size:.62rem; letter-spacing:2px; color:#666; margin-bottom:10px; display:flex; justify-content:space-between; }
  .fxrow { display:flex; flex-wrap:wrap; gap:6px; margin-bottom:12px; }
  .fx { flex:1 1 28%; padding:8px 2px; background:transparent; border:1px solid var(--bd); border-radius:7px;
    color:#888; font-family:inherit; font-size:.6rem; letter-spacing:1px; cursor:pointer; transition:.15s; }
  .fx.act { border-color:var(--cy); color:var(--cy); box-shadow:0 0 10px rgba(0,229,255,.25) inset; }
  #wheel { width:168px; height:168px; border-radius:50%; margin:4px auto 12px; position:relative; touch-action:none;
    background:radial-gradient(circle,#fff 0%,rgba(255,255,255,0) 72%),
               conic-gradient(red,#f0f,#00f,#0ff,#0f0,#ff0,red); }
  #wh { width:20px; height:20px; border-radius:50%; border:2px solid #fff; box-shadow:0 0 6px #000;
    position:absolute; left:80%; top:50%; transform:translate(-50%,-50%); pointer-events:none; background:#00e5ff; }
  .hint { font-size:.55rem; color:#555; letter-spacing:1px; text-align:center; margin-top:4px; }
  .btn { width:100%; max-width:360px; padding:8px; background:transparent; border:1px solid #333;
    border-radius:8px; color:#888; font-family:inherit; font-size:.72rem; letter-spacing:2px; cursor:pointer; }
  .btn:active { border-color:var(--cy); color:var(--cy); }
  #ota { margin-top:12px; font-size:.65rem; letter-spacing:2px; color:#444; text-decoration:none; border-bottom:1px solid #222; }
</style>
</head>
<body>
<header><h1>EV-Bot</h1><p>DIFFERENTIAL DRIVE - CAN LINK</p></header>

<div class="row" style="width:100%;max-width:360px;">
  <div id="dot"></div><span id="conn">DISCONNECTED</span>
  <span id="pill">- - -</span>
</div>

<div class="seg">
  <button id="m-man"  class="act" onclick="setMode(0)">MANUAL</button>
  <button id="m-aut"  onclick="setMode(1)">AUTO</button>
  <button id="m-tilt" onclick="setMode(2)">TILT</button>
</div>

<button id="act" onclick="actBtn()">EMERGENCY STOP</button>

<div class="tel">
  <div class="box"><div class="l">LEFT</div><div class="v" id="t-l">0</div></div>
  <div class="box"><div class="l">RIGHT</div><div class="v" id="t-r">0</div></div>
  <div class="box"><div class="l">FRONT</div><div class="v" id="t-d">--</div></div>
  <div class="box"><div class="l">SCAN</div><div class="v" id="t-s">90deg</div></div>
  <div class="box"><div class="l">REAR</div><div class="v" id="t-rear">--</div></div>
  <div class="box"><div class="l">CLIFF</div><div class="v" id="t-cliff">OK</div></div>
  <div class="box"><div class="l">SPEED</div><div class="v" id="t-spd">0rpm</div></div>
</div>

<div id="zone"><div id="knob"></div><div class="auto-tag">AUTO</div></div>

<div class="sl">
  <div class="lab"><span id="spd-lab">MAX SPEED</span><span id="spd-val">45%</span></div>
  <input type="range" id="spd" min="20" max="100" value="45">
</div>

<div class="sl manual-only" id="scan-grp">
  <div class="lab"><span>SCAN DIRECTION</span><span id="srv-val">90deg</span></div>
  <input type="range" id="srv" min="0" max="180" value="90">
</div>
<button class="btn manual-only" id="center" onclick="centerScan()">CENTER SCANNER</button>

<div class="panel">
  <div class="hd"><span>LED EFFECTS</span><span id="bri-val">BRI 60</span></div>
  <div class="fxrow">
    <button class="fx act" data-fx="0" onclick="setFx(0)">SOLID</button>
    <button class="fx" data-fx="1" onclick="setFx(1)">RAINBOW</button>
    <button class="fx" data-fx="2" onclick="setFx(2)">POLICE</button>
    <button class="fx" data-fx="3" onclick="setFx(3)">FADE</button>
    <button class="fx" data-fx="4" onclick="setFx(4)">BREATHE</button>
    <button class="fx" data-fx="5" onclick="setFx(5)">CENTER</button>
  </div>
  <div id="wheel"><div id="wh"></div></div>
  <input type="range" id="bri" min="5" max="200" value="60">
  <div class="hint">effects show in MANUAL - AUTO = blue + strip distance</div>
</div>

<a id="ota" href="/update" target="_blank">FIRMWARE UPDATE</a>

<script>
  let ws, mode = 0, state = 0;
  let maxSpeed = 45, dragging = false;
  function connect(){
    ws = new WebSocket('ws://'+location.hostname+'/ws');
    ws.onopen  = ()=>setConn(true);
    ws.onclose = ()=>{ setConn(false); setTimeout(connect,2000); };
    ws.onerror = ()=>ws.close();
    ws.onmessage = (e)=>{ if(e.data[0]==='S') parseStatus(e.data); };
  }
  function setConn(c){ document.getElementById('dot').className=c?'on':'';
    document.getElementById('conn').textContent=c?'CONNECTED':'DISCONNECTED'; }
  function parseStatus(s){
    const p=s.split(',');
    mode=+p[1]; state=+p[2];
    const d=+p[3], srv=+p[4], rear=+p[5], cliff=+p[6], L=+p[7], R=+p[8];
    const rmm=+p[9], rpm=+p[10], rok=+p[11];
    document.getElementById('t-d').textContent = d>=999?'inf':d+'cm';
    document.getElementById('t-s').textContent = srv+'deg';
    document.getElementById('t-l').textContent = L;
    document.getElementById('t-r').textContent = R;
    const re=document.getElementById('t-rear');
    if (rok) { re.textContent=(rmm/10).toFixed(0)+'cm'; re.style.color=rear?'var(--rd)':'var(--cy)'; }
    else     { re.textContent='--';                     re.style.color='var(--am)'; }
    document.getElementById('t-spd').textContent = rpm+'rpm';
    const ce=document.getElementById('t-cliff'); ce.textContent=cliff?'EDGE!':'OK';  ce.style.color=cliff?'var(--rd)':'var(--cy)';
    syncMode(); paintState();
  }
  const PILL={0:['CLEAR','var(--gn)'],1:['CAUTION','var(--am)'],2:['HALTED','var(--rd)'],3:['AUTO RUN','var(--cy)'],4:['REAR STOP','var(--am)'],9:['NO LINK','var(--rd)']};
  function paintState(){
    const a=PILL[state]||['-','#888']; const txt=a[0], col=a[1];
    const pill=document.getElementById('pill'); pill.textContent=txt; pill.style.color=col; pill.style.borderColor=col;
    const act=document.getElementById('act');
    if(state===2){ act.className='resume'; act.textContent='RESUME'; }
    else        { act.className='';        act.textContent='EMERGENCY STOP'; }
  }
  function setMode(m){ ws&&ws.send(m==2?'mode:tilt':(m==1?'mode:auto':'mode:manual')); mode=m; syncMode(); }
  function syncMode(){
    document.getElementById('m-man').className  = mode==0?'act':'';
    document.getElementById('m-aut').className  = mode==1?'act':'';
    document.getElementById('m-tilt').className = mode==2?'act':'';
    document.getElementById('zone').className   = mode==0?'':'locked';
    document.querySelector('#zone .auto-tag').textContent = mode==2?'TILT':'AUTO';
    document.getElementById('spd-lab').textContent = mode==0?'MAX SPEED':(mode==2?'TILT SPEED':'CRUISE SPEED');
    document.querySelectorAll('.manual-only').forEach(el=>el.classList.toggle('hide', mode!=0));
  }
  function actBtn(){ if(state===2) ws.send('resume'); else ws.send('estop'); }
  function centerScan(){ if(mode)return; document.getElementById('srv').value=90; sendServo(90); }
  const zone=document.getElementById('zone'), knob=document.getElementById('knob');
  function getPos(e){
    const r=zone.getBoundingClientRect(), cx=r.left+r.width/2, cy=r.top+r.height/2, rad=r.width/2-33;
    let dx=(e.touches?e.touches[0].clientX:e.clientX)-cx, dy=(e.touches?e.touches[0].clientY:e.clientY)-cy;
    const dist=Math.hypot(dx,dy); if(dist>rad){dx=dx*rad/dist;dy=dy*rad/dist;}
    return {dx,dy,rad,x:Math.round(dx/rad*100),y:Math.round(-dy/rad*100)};
  }
  function apply(pos){
    knob.style.left=(50+pos.dx/pos.rad*50)+'%'; knob.style.top=(50+pos.dy/pos.rad*50)+'%';
    if(ws&&ws.readyState===1) ws.send('x:'+pos.x+',y:'+pos.y);
  }
  function reset(){ knob.style.left='50%'; knob.style.top='50%'; knob.classList.remove('act');
    if(ws&&ws.readyState===1) ws.send('x:0,y:0'); }
  zone.addEventListener('touchstart',e=>{if(mode)return; e.preventDefault(); dragging=true; knob.classList.add('act'); apply(getPos(e));});
  zone.addEventListener('touchmove', e=>{if(mode)return; e.preventDefault(); if(dragging)apply(getPos(e));});
  zone.addEventListener('touchend',  ()=>{dragging=false; reset();});
  zone.addEventListener('mousedown', e=>{if(mode)return; dragging=true; knob.classList.add('act'); apply(getPos(e));});
  document.addEventListener('mousemove',e=>{if(dragging)apply(getPos(e));});
  document.addEventListener('mouseup', ()=>{if(dragging){dragging=false; reset();}});
  document.getElementById('spd').addEventListener('input',function(){
    maxSpeed=parseInt(this.value); document.getElementById('spd-val').textContent=maxSpeed+'%';
    if(ws&&ws.readyState===1) ws.send('spd:'+maxSpeed);
  });
  let srvT=null;
  document.getElementById('srv').addEventListener('input',function(){
    document.getElementById('srv-val').textContent=parseInt(this.value)+'deg';
    if(mode)return;
    if(!srvT) srvT=setTimeout(()=>{ sendServo(180-parseInt(document.getElementById('srv').value)); srvT=null; },50);
  });
  function sendServo(a){ if(ws&&ws.readyState===1) ws.send('s:'+a); document.getElementById('srv-val').textContent=a+'deg'; }
  function setFx(n){
    if(ws&&ws.readyState===1) ws.send('fx:'+n);
    document.querySelectorAll('.fx').forEach(b=>b.classList.toggle('act', +b.dataset.fx===n));
  }
  function hsv2rgb(h,s,v){
    const c=v*s, x=c*(1-Math.abs((h/60)%2-1)), m=v-c; let r=0,g=0,b=0;
    if(h<60){r=c;g=x;} else if(h<120){r=x;g=c;} else if(h<180){g=c;b=x;}
    else if(h<240){g=x;b=c;} else if(h<300){r=x;b=c;} else {r=c;b=x;}
    return [Math.round((r+m)*255),Math.round((g+m)*255),Math.round((b+m)*255)];
  }
  const wheel=document.getElementById('wheel'), wh=document.getElementById('wh');
  let wheelDrag=false, wT=null;
  function wheelPick(e){
    const r=wheel.getBoundingClientRect(), cx=r.left+r.width/2, cy=r.top+r.height/2, rad=r.width/2;
    let dx=(e.touches?e.touches[0].clientX:e.clientX)-cx, dy=(e.touches?e.touches[0].clientY:e.clientY)-cy;
    let dist=Math.hypot(dx,dy); if(dist>rad){dx=dx*rad/dist;dy=dy*rad/dist;dist=rad;}
    wh.style.left=(50+dx/rad*50)+'%'; wh.style.top=(50+dy/rad*50)+'%';
    let hue=(Math.atan2(dy,dx)*180/Math.PI+360)%360, sat=Math.min(dist/rad,1);
    const c2=hsv2rgb(hue,sat,1); const r2=c2[0],g2=c2[1],b2=c2[2];
    wh.style.background='rgb('+r2+','+g2+','+b2+')';
    if(!wT) wT=setTimeout(()=>{ if(ws&&ws.readyState===1) ws.send('rgb:'+r2+','+g2+','+b2); wT=null; },40);
  }
  wheel.addEventListener('touchstart',e=>{e.preventDefault(); wheelDrag=true; wheelPick(e);});
  wheel.addEventListener('touchmove', e=>{e.preventDefault(); if(wheelDrag)wheelPick(e);});
  wheel.addEventListener('touchend',  ()=>wheelDrag=false);
  wheel.addEventListener('mousedown', e=>{wheelDrag=true; wheelPick(e);});
  document.addEventListener('mousemove',e=>{if(wheelDrag)wheelPick(e);});
  document.addEventListener('mouseup', ()=>wheelDrag=false);
  document.getElementById('bri').addEventListener('input',function(){
    document.getElementById('bri-val').textContent='BRI '+this.value;
    if(ws&&ws.readyState===1) ws.send('bri:'+this.value);
  });
  connect();
</script>
</body>
</html>
)rawliteral";

// --- RGB engine -------------------------------------------------------------
void applyBrightness() { onboard.setBrightness(ledBri); strip.setBrightness(ledBri); }
void extRGB(uint8_t r, uint8_t g, uint8_t b) {
  r = (uint16_t)r * ledBri / 255; g = (uint16_t)g * ledBri / 255; b = (uint16_t)b * ledBri / 255;
#if RGB_COMMON_ANODE
  r = 255 - r; g = 255 - g; b = 255 - b;
#endif
  ledcWrite(RGB_R_PIN, r); ledcWrite(RGB_G_PIN, g); ledcWrite(RGB_B_PIN, b);
}
void fillAll(uint8_t r, uint8_t g, uint8_t b) {
  onboard.setPixelColor(0, onboard.Color(r, g, b));
  extRGB(r, g, b);
  for (int i = 0; i < STRIP_COUNT; i++) strip.setPixelColor(i, strip.Color(r, g, b));
}
void showAll() { onboard.show(); strip.show(); }

void stripDistance() {
  int d = constrain(currentDistance, STOP_DISTANCE, CLEAR_DISTANCE);
  int t = map(d, STOP_DISTANCE, CLEAR_DISTANCE, 0, 100);
  uint8_t r = map(100 - t, 0, 100, 0, 200), g = map(t, 0, 100, 0, 200);
  int lit = constrain(map(t, 0, 100, STRIP_COUNT, 1), 1, STRIP_COUNT);
  for (int i = 0; i < STRIP_COUNT; i++) strip.setPixelColor(i, (i < lit) ? strip.Color(r, g, 0) : 0);
}
void stripCenterOut() {
  int d = constrain(currentDistance, STOP_DISTANCE, CLEAR_DISTANCE);
  int t = map(d, STOP_DISTANCE, CLEAR_DISTANCE, 0, 100);
  uint8_t r = map(100 - t, 0, 100, 0, 200), g = map(t, 0, 100, 0, 200);
  int mid = STRIP_COUNT / 2, reach = constrain(map(t, 0, 100, mid, 0), 0, mid);
  for (int i = 0; i < STRIP_COUNT; i++)
    strip.setPixelColor(i, (abs(i - mid) <= reach) ? strip.Color(r, g, 0) : 0);
}

void runEffect() {
  switch (fxMode) {
    case 0: fillAll(baseR, baseG, baseB); break;
    case 1: { uint16_t base = fxStep * 256;
      onboard.setPixelColor(0, onboard.ColorHSV(base));
      uint32_t ec = onboard.ColorHSV(base); extRGB((ec>>16)&0xFF,(ec>>8)&0xFF,ec&0xFF);
      for (int i = 0; i < STRIP_COUNT; i++) strip.setPixelColor(i, strip.ColorHSV(base + (uint32_t)i*65535/STRIP_COUNT)); break; }
    case 2: { bool ph=(fxStep/3)&1; uint32_t red=strip.Color(255,0,0), blue=strip.Color(0,0,255);
      onboard.setPixelColor(0, ph?blue:red); extRGB(ph?0:255,0,ph?255:0);
      for (int i=0;i<STRIP_COUNT;i++){ bool l=i<STRIP_COUNT/2; strip.setPixelColor(i, l?(ph?red:0):(ph?0:blue)); } break; }
    case 3: { uint16_t hue=fxStep*256;
      onboard.setPixelColor(0, onboard.ColorHSV(hue));
      uint32_t ec=onboard.ColorHSV(hue); extRGB((ec>>16)&0xFF,(ec>>8)&0xFF,ec&0xFF);
      for (int i=0;i<STRIP_COUNT;i++) strip.setPixelColor(i, strip.ColorHSV(hue)); break; }
    case 4: { float ph=(sinf(fxStep*0.12f)+1.0f)*0.5f; fillAll(baseR*ph, baseG*ph, baseB*ph); break; }
    case 5: onboard.setPixelColor(0, onboard.Color(baseR,baseG,baseB)); extRGB(baseR,baseG,baseB); stripCenterOut(); break;
  }
}
void updateLeds() {
  if (millis() - lastLed < LED_TICK_MS) return;
  lastLed = millis(); fxStep++;
  if (rxState == 2)       fillAll(200, 0, 0);                       // halt -> red
  else if (uiMode == 1) { onboard.setPixelColor(0,onboard.Color(0,0,180)); extRGB(0,0,180); stripDistance(); }
  else                    runEffect();                              // manual + tilt show effects
  showAll();
}

// --- WebSocket: UI -> command state -----------------------------------------
void onWsEvent(AsyncWebSocket* s, AsyncWebSocketClient* c, AwsEventType type,
               void* arg, uint8_t* data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:    Serial.printf("[WS] #%lu up\n", c->id()); break;
    case WS_EVT_DISCONNECT: Serial.printf("[WS] #%lu down\n", c->id()); cmdX = cmdY = 0; break;
    case WS_EVT_DATA: {
      AwsFrameInfo* info = (AwsFrameInfo*)arg;
      if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
        String m = ""; for (size_t i = 0; i < len; i++) m += (char)data[i];
        if      (m == "estop")       { cmdEstop = true; }
        else if (m == "resume")      { cmdEstop = false; resumePulse = true; }
        else if (m == "mode:auto")   { uiMode = 1; cmdX = cmdY = 0; }
        else if (m == "mode:manual") { uiMode = 0; cmdX = cmdY = 0; }
        else if (m == "mode:tilt")   { uiMode = 2; cmdX = cmdY = 0; }
        else if (m.startsWith("spd:")) { cmdSpeed = constrain(m.substring(4).toInt(), 20, 100); }
        else if (m.startsWith("s:"))   { cmdServo = constrain(m.substring(2).toInt(), 0, 180); }
        else if (m.startsWith("fx:"))  { fxMode = constrain(m.substring(3).toInt(), 0, 5); }
        else if (m.startsWith("bri:")) { ledBri = constrain(m.substring(4).toInt(), 0, BRI_MAX); applyBrightness(); }
        else if (m.startsWith("rgb:")) {
          int a = m.indexOf(',', 4), b = m.indexOf(',', a + 1);
          if (a > 0 && b > 0) { baseR = m.substring(4, a).toInt(); baseG = m.substring(a+1, b).toInt(); baseB = m.substring(b+1).toInt(); }
        } else {
          int xi = m.indexOf("x:"), yi = m.indexOf(",y:");
          if (xi >= 0 && yi >= 0 && uiMode == 0) {              // joystick only in MANUAL
            cmdX = constrain(m.substring(xi+2, yi).toInt(), -100, 100);
            cmdY = constrain(m.substring(yi+3).toInt(), -100, 100);
          }
        }
      }
      break;
    }
    default: break;
  }
}

// --- ESP-NOW receive (XIAO tilt) --------------------------------------------
void onEspNowRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len < 1) return;
  if (data[0] == PKT_DRIVE && len >= (int)sizeof(DrivePacket)) {
    DrivePacket p; memcpy(&p, data, sizeof(p));
    tiltX = p.x; tiltY = p.y; tiltDeadman = p.deadman ? true : false;
    tiltServo = p.servo;
    if (p.resume) { cmdEstop = false; resumePulse = true; }   // XIAO deadman re-press = resume
    lastTilt = millis();
    if (!xiaoPeerKnown) {                              // learn XIAO MAC -> telemetry back-channel
      memcpy(xiaoMAC, info->src_addr, 6);
      esp_now_peer_info_t peer = {};
      memcpy(peer.peer_addr, xiaoMAC, 6);
      peer.channel = ESPNOW_CHANNEL; peer.ifidx = WIFI_IF_STA; peer.encrypt = false;
      esp_now_add_peer(&peer);
      xiaoPeerKnown = true;
    }
  }
  else if (data[0] == PKT_CTRL && len >= (int)sizeof(CtrlPacket)) {
    CtrlPacket c; memcpy(&c, data, sizeof(c));
    switch (c.field) {
      case 0: uiMode   = constrain(c.value, 0, 2); cmdX = cmdY = 0; break;
      case 1: cmdSpeed = constrain(c.value, 20, 100); break;
      case 2: fxMode   = constrain(c.value, 0, 5); break;
    }
  }
}

void sendTlmToXiao() {                                 // PKT_TLM S3 -> XIAO @10Hz
  if (!xiaoPeerKnown) return;
  TlmPacket t;
  t.type   = PKT_TLM;
  int d = currentDistance;
  t.distLo = d & 0xFF; t.distHi = (d >> 8) & 0xFF;
  t.state  = (uint8_t)rxState;
  t.rear   = rearBlocked ? 1 : 0;
  t.cliff  = cliffEdge ? 1 : 0;
  t.servo  = (uint8_t)servoAngle;
  t.rearLo = rearMm & 0xFF;   t.rearHi = (rearMm >> 8) & 0xFF;
  t.spdLo  = speedRpm & 0xFF; t.spdHi  = (speedRpm >> 8) & 0xFF;
  esp_now_send(xiaoMAC, (uint8_t*)&t, sizeof(t));
}

// --- CAN bridge -------------------------------------------------------------
void sendCommand() {                                  // 0x100 ESP -> Nucleo
  uint8_t b[8];
  b[0] = (uiMode == 1) ? 1 : 0;                        // AUTO=1, MANUAL/TILT=0
  b[1] = (int8_t)cmdX;
  b[2] = (int8_t)cmdY;
  b[3] = (uint8_t)cmdServo;
  b[4] = (cmdEstop ? 0x01 : 0) | (resumePulse ? 0x02 : 0);
  b[5] = (uint8_t)cmdSpeed;
  b[6] = 0; b[7] = 0;
  if (canOK) CAN.sendMsgBuf(ID_CMD, 0, 8, b);
  resumePulse = false;
}
void pollTelemetry() {                                // 0x200 Nucleo -> ESP
  if (!canOK) return;
  while (CAN.checkReceive() == CAN_MSGAVAIL) {
    unsigned long id; uint8_t len, b[8];
    CAN.readMsgBuf(&id, &len, b);
    if (id == ID_TLM && len >= 8) {
      currentDistance = b[0] | (b[1] << 8);
      rearBlocked = b[2]; cliffEdge = b[3];
      servoAngle = b[4];  rxState = b[5];
      lastL = (int8_t)b[6]; lastR = (int8_t)b[7];
      lastTlm = millis();
    }
    else if (id == ID_TLM2 && len >= 5) {
      rearMm    = b[0] | (b[1] << 8);
      speedRpm  = b[2] | (b[3] << 8);
      rearValid = b[4];
    }
  }
}
void broadcastStatus() {
  int st = rxState;
  if (millis() - lastTlm > 600) st = 9;               // CAN link lost
  String s = "S," + String(uiMode) + "," + String(st) + "," +
             String(currentDistance) + "," + String(servoAngle) + "," +
             String(rearBlocked ? 1 : 0) + "," + String(cliffEdge ? 1 : 0) + "," +
             String(lastL) + "," + String(lastR) + "," +
             String(rearMm) + "," + String(speedRpm) + "," + String(rearValid ? 1 : 0);
            ws.textAll(s);
}

// --- OTA --------------------------------------------------------------------
void onOTAStart()   { otaInProgress = true; cmdEstop = true; fillAll(40,0,40); showAll(); }
void onOTAProgress(size_t cur, size_t fin) {
  if (millis() - otaProgressMs > 300) { otaProgressMs = millis();
    static bool b=false; b=!b; fillAll(b?40:0,0,b?40:0); showAll(); }
}
void onOTAEnd(bool ok) { if (ok) { fillAll(0,60,0); showAll(); }
  else { fillAll(60,0,0); showAll(); otaInProgress = false; cmdEstop = false; } }

// --- Setup ------------------------------------------------------------------
void setup() {
  Serial.begin(115200); delay(400);
  Serial.println("\n=== EV-Bot BRAIN (CAN bridge + ESP-NOW tilt) ===");
  onboard.begin(); strip.begin();
  ledcAttach(RGB_R_PIN, 5000, 8); ledcAttach(RGB_G_PIN, 5000, 8); ledcAttach(RGB_B_PIN, 5000, 8);
  applyBrightness(); fillAll(0,0,40); showAll();

  // SPI + MCP2515
  SPI.begin(CAN_SCK, CAN_MISO, CAN_MOSI, CAN_CS);
  if (CAN.begin(MCP_ANY, CAN_500KBPS, CAN_CRYSTAL) == CAN_OK) {
    CAN.setMode(MCP_NORMAL); canOK = true;
    Serial.println("[CAN] MCP2515 init OK @500k");
  } else {
    Serial.println("[CAN] MCP2515 INIT FAILED - check wiring/crystal");
  }

  // WiFi: AP + STA together, AP pinned to ESPNOW_CHANNEL so ESP-NOW + UI coexist
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID, AP_PASSWORD, ESPNOW_CHANNEL);
  Serial.printf("[WiFi] AP %s | %s | ch %d\n", AP_SSID, WiFi.softAPIP().toString().c_str(), ESPNOW_CHANNEL);
  uint8_t mac[6]; esp_wifi_get_mac(WIFI_IF_STA, mac);
  Serial.printf("[ESP-NOW] give the XIAO this STA MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                mac[0],mac[1],mac[2],mac[3],mac[4],mac[5]);

  // ESP-NOW (receive only - no peer needed for RX)
  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    Serial.printf("[ESP-NOW] ready, ch %d\n", ESPNOW_CHANNEL);
  } else {
    Serial.println("[ESP-NOW] init FAILED");
  }

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* r){ r->send_P(200, "text/html", INDEX_HTML); });
  ElegantOTA.begin(&server); ElegantOTA.setAutoReboot(true);
  ElegantOTA.onStart(onOTAStart); ElegantOTA.onProgress(onOTAProgress); ElegantOTA.onEnd(onOTAEnd);
  server.begin();
  Serial.println("[Server] http://192.168.4.1");
}

// --- Loop -------------------------------------------------------------------
void loop() {
  ElegantOTA.loop();
  ws.cleanupClients();
  if (otaInProgress) { updateLeds(); return; }

  pollTelemetry();

  // TILT mode: feed XIAO tilt into the command, gated by deadman + freshness
  if (uiMode == 2) {
    cmdServo = tiltServo;                                  // scanner from XIAO L/R buttons
    if (tiltDeadman && (millis() - lastTilt < 300)) { cmdX = tiltX; cmdY = tiltY; }
    else                                            { cmdX = 0;     cmdY = 0;     }
  }

  if (millis() - lastCmdSend > 20)   { lastCmdSend = millis();   sendCommand(); }     // 50 Hz
  if (millis() - lastBroadcast > 100){ lastBroadcast = millis(); broadcastStatus(); } // 10 Hz
  if (millis() - lastTlmTx > 100)    { lastTlmTx = millis();     sendTlmToXiao(); }   // 10 Hz -> XIAO
  updateLeds();
}
