/*
  ESP32-C6 Super Mini – Uzaktan kumandali denge robotu (v27 – egitim modu + canli grafik)
  Denge: BalancingWii / B-ROBOT yapisi (PD aci -> ivme -> hiz, hiz+konum -> hedef aci)
  Kumanda: Wi-Fi AP + captive portal + WebSocket joystick
  Hareket: joystick -> referans yol; robot bu yolu takip eder (ileri/geri esit hiz)
  Egitim modu: P / I / D 270 derece sanal potansiyometreler + RESET + canli aci grafigi

  KULLANIM:
    1) Guc ver, robotu DIK tut -> 1 bip -> 3 sn olcum -> 2 bip
    2) Robotu yere dik koy, 1 sn sakin kalinca dengeye gecer
    3) Telefonda Wi-Fi: "DengeRobotu" / sifre "12345678" -> arayuz kendiliginden acilir
       (acilmazsa tarayicida http://192.168.4.1)
  Kutuphaneler: ESP Async WebServer + Async TCP (ESP32Async)
*/

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <DNSServer.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>

// ================== WI-FI ==================
const char *AP_SSID = "DengeRobotu";
const char *AP_PASS = "12345678";

// ================== ROBOT OLCULERI ==================
#define WHEEL_DIAMETER_MM  100.0f
#define COM_HEIGHT_MM      40.0f

// ================== PINLER ==================
#define PIN_R_STEP  0
#define PIN_R_DIR   1
#define PIN_L_STEP  2
#define PIN_L_DIR   6
#define PIN_EN      9
#define PIN_SDA     7
#define PIN_SCL     8
#define PIN_MS1     14
#define PIN_MS2     15
#define PIN_MS3     18
#define MPU_ADDR    0x68

// ================== YON AYARLARI ==================
#define INVERT_R    true
#define INVERT_L    false
#define ANGLE_SIGN  -1
#define STEER_SIGN  -1

// ================== EL KALIBRASYONU ==================
const uint32_t CAL_SETTLE_MS = 2000;
const int      CAL_SAMPLES   = 600;    // 3 sn x 200 Hz
const float    CAL_MAX_STD   = 1.5f;

// ================== GUVENLIK / BASLAMA ==================
const float    START_ANGLE    = 3.0f;
const float    START_RATE     = 15.0f;
const uint32_t START_HOLD_MS  = 1000;
const float    FALL_ANGLE     = 40.0f;
const uint32_t LIFT_MS        = 300;

// ================== IC DONGU (DENGE) ==================
const float WN        = 11.0f;
const float ZETA      = 2.0f;
const float RATE_LPF  = 0.6f;

// ================== DIS DONGU (KONUM / HIZ) ==================
const float STOP_W       = 1.0f;
const float STOP_Z       = 1.0f;
const float STOP_KI_REL  = 0.3f;
const float I_ZONE_M     = 0.05f;
const float I_SPEED_MS   = 0.03f;
const float MAX_POS_ANG  = 3.0f;
const float MAX_I_ANG    = 2.0f;
const float REBASE_M     = 0.60f;
const uint32_t RELEASE_MS = 1500;

// ================== EGITIM MODU SINIRLARI (%) ==================
const int P_MIN = 85, P_MAX = 250;
const int I_MIN = 0,  I_MAX = 400;
const int D_MIN = 60, D_MAX = 250;

// ================== KUMANDA ==================
const float    MAX_DRIVE_MS   = 0.25f;    // tam joystick hizi [m/s]
const float    DRIVE_ACC_MS2  = 0.5f;     // hizlanma / yavaslama rampasi [m/s^2]
const float    MAX_STEER      = 600.0f;   // donus: teker farki [1/16 adim/s]
const float    STEER_RATE     = 3000.0f;  // donus rampasi [adim/s^2]
const float    JOY_DEADZONE   = 0.05f;
const float    STOP_SPEED_MS  = 0.03f;
const uint32_t CMD_TIMEOUT_MS = 500;

// ================== GENEL SABITLER ==================
const uint32_t TIMER_HZ     = 40000;
const uint32_t LOOP_MS      = 2;        // 500 Hz kontrol gorevi
const float ALPHA           = 0.9985f;
const float GYRO_SCALE      = 65.5f;
const float MAX_SPEED       = 8000.0f;
const float MAX_ACCEL_MS2   = 5.0f;
const float MAX_TARGET_ANG  = 6.0f;
const float DEG2RAD         = 0.0174533f;
const float G               = 9.81f;

// ================== HESAPLANAN DEGERLER ==================
float STEPS_PER_M, MAX_ACCEL, RATE_COMP;
float KP, KD, KV, KX, KI;
float angleOffset = 0.0f;

// egitim modu yuzdeleri (100 = mevcut ayar)
volatile int pctP = 100, pctI = 100, pctD = 100;

void computeGains() {
  float L = COM_HEIGHT_MM / 1000.0f;
  STEPS_PER_M = 3200.0f / (PI * WHEEL_DIAMETER_MM / 1000.0f);
  float k = DEG2RAD * STEPS_PER_M;
  float u = 1.0f / DEG2RAD / STEPS_PER_M;
  KP = (G + L * WN * WN) * k;
  KD = (2.0f * ZETA * WN * L) * k;
  KV = (2.0f * STOP_Z * STOP_W / G) * u;
  KX = (STOP_W * STOP_W / G) * u;
  KI = KX * STOP_KI_REL;
  RATE_COMP = L * k;
  MAX_ACCEL = MAX_ACCEL_MS2 * STEPS_PER_M;
}

// ================== STEP URETIMI (donanim zamanlayici) ==================
hw_timer_t *stepTimer = nullptr;
volatile int32_t spdR = 0, spdL = 0;
volatile uint32_t accR = 0, accL = 0;
volatile bool highR = false, highL = false;

void IRAM_ATTR onStepTimer() {
  int32_t s = spdR;
  accR += (s > 0) ? s : -s;
  if (highR) { digitalWrite(PIN_R_STEP, LOW); highR = false; }
  else if (accR >= TIMER_HZ) {
    accR -= TIMER_HZ;
    digitalWrite(PIN_R_DIR, ((s > 0) != INVERT_R) ? HIGH : LOW);
    digitalWrite(PIN_R_STEP, HIGH);
    highR = true;
  }
  s = spdL;
  accL += (s > 0) ? s : -s;
  if (highL) { digitalWrite(PIN_L_STEP, LOW); highL = false; }
  else if (accL >= TIMER_HZ) {
    accL -= TIMER_HZ;
    digitalWrite(PIN_L_DIR, ((s > 0) != INVERT_L) ? HIGH : LOW);
    digitalWrite(PIN_L_STEP, HIGH);
    highL = true;
  }
}

void setSpeeds(float left, float right) {
  spdL = (int32_t)left;
  spdR = (int32_t)right;
}

void motorsEnable(bool on) { digitalWrite(PIN_EN, on ? LOW : HIGH); }

void setMicrostep16() {
  digitalWrite(PIN_MS1, HIGH);
  digitalWrite(PIN_MS2, HIGH);
  digitalWrite(PIN_MS3, HIGH);
}

void beep(int count) {
  motorsEnable(true);
  for (int k = 0; k < count; k++) {
    for (int j = 0; j < 300; j++) {
      bool d = j & 1;
      digitalWrite(PIN_R_DIR, d);
      digitalWrite(PIN_L_DIR, d);
      digitalWrite(PIN_R_STEP, HIGH);
      digitalWrite(PIN_L_STEP, HIGH);
      delayMicroseconds(5);
      digitalWrite(PIN_R_STEP, LOW);
      digitalWrite(PIN_L_STEP, LOW);
      delayMicroseconds(400);
    }
    delay(150);
  }
  motorsEnable(false);
}

// ================== MPU6050 ==================
float gyroBiasZ = 0;

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool mpuReadRaw(int16_t v[7]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint16_t)MPU_ADDR, (size_t)14, true) != 14) return false;
  for (int i = 0; i < 7; i++) v[i] = (Wire.read() << 8) | Wire.read();
  return true;
}

void mpuInit() {
  mpuWrite(0x6B, 0x01);
  delay(100);
  mpuWrite(0x19, 0x00);
  mpuWrite(0x1A, 0x04);   // DLPF 20 Hz
  mpuWrite(0x1B, 0x08);   // +-500 dps
  mpuWrite(0x1C, 0x00);   // +-2 g
  int16_t v[7];
  Serial.println(mpuReadRaw(v) ? "MPU OK" : "MPU BULUNAMADI!");
}

float accAngleFromRaw(const int16_t v[7]) {
  return atan2f(-(float)v[1], (float)v[0]) * RAD_TO_DEG * ANGLE_SIGN;
}

bool readIMU(float &accAngle, float &rate, float &accNorm) {
  int16_t v[7];
  if (!mpuReadRaw(v)) return false;
  float ax = v[0] / 16384.0f, ay = v[1] / 16384.0f, az = v[2] / 16384.0f;
  accNorm  = sqrtf(ax * ax + ay * ay + az * az);
  accAngle = accAngleFromRaw(v);
  rate     = ((float)v[6] - gyroBiasZ) / GYRO_SCALE * ANGLE_SIGN;
  return true;
}

// ================== EL KALIBRASYONU (3 sn) ==================
float calBuf[CAL_SAMPLES];

void calibrateUpright() {
  while (true) {
    beep(1);
    Serial.println("Robotu DIK tut! 2 sn sonra 3 sn olcum basliyor...");
    delay(CAL_SETTLE_MS);

    int n = 0;
    double sumGz = 0;
    while (n < CAL_SAMPLES) {
      int16_t v[7];
      if (mpuReadRaw(v)) { calBuf[n++] = accAngleFromRaw(v); sumGz += v[6]; }
      vTaskDelay(pdMS_TO_TICKS(5));
    }

    double sum = 0, sq = 0;
    for (int i = 0; i < n; i++) { sum += calBuf[i]; sq += calBuf[i] * calBuf[i]; }
    float mean = sum / n;
    float std  = sqrt(fmax(0.0, sq / n - (double)mean * mean));

    double sum2 = 0; int n2 = 0;
    for (int i = 0; i < n; i++) {
      if (fabsf(calBuf[i] - mean) <= 2.0f * std + 0.05f) { sum2 += calBuf[i]; n2++; }
    }
    float upright = n2 ? sum2 / n2 : mean;

    Serial.printf("Ortalama:%.3f  Sapma:%.3f  Kullanilan:%d/%d  -> DIK = %.3f derece\n",
                  mean, std, n2, n, upright);

    if (std > CAL_MAX_STD) {
      Serial.println("Cok hareket vardi, olcum tekrarlaniyor...");
      beep(3);
      delay(1000);
      continue;
    }

    gyroBiasZ   = sumGz / n;
    angleOffset = upright;
    beep(2);
    Serial.println("Kalibrasyon tamam. Robotu dik koy, 1 sn sakin kalinca baslar.");
    return;
  }
}

// ================== KUMANDA VERISI ==================
volatile int8_t   joyX = 0, joyY = 0;
volatile uint32_t lastCmdMs = 0;

// ================== DURUM ==================
enum Mode { HOLD, DRIVE, STOPPING };
const char *MODE_NAME[] = { "BEKLEME", "SURUS", "DURUS" };
Mode mode = HOLD;

float angle = 0, rate = 0, rateF = 0;
float motorSpeed = 0, estSpeed = 0, targetAngle = 0;
float wheelPos = 0;     // referans yola gore konum hatasi [adim]
float iAng = 0;         // I terimi: dik konum telafisi [derece] (sadece BEKLEMEDE ogrenir)
float vCmd = 0, steer = 0;
bool running = false;
uint32_t startMs = 0, uprightSince = 0, satSince = 0;
volatile float teleAngle = 0, teleTarget = 0, teleSpeed = 0;
volatile bool teleRunning = false;
volatile int teleMode = 0;

void resetControl() {
  motorSpeed = estSpeed = targetAngle = 0;
  wheelPos = iAng = 0;
  vCmd = steer = 0;
  satSince = 0;
  mode = HOLD;
  setSpeeds(0, 0);
}

void stopRobot(const char *why) {
  running = false;
  resetControl();
  motorsEnable(false);
  uprightSince = 0;
  Serial.printf("DUR: %s\n", why);
}

// ================== KONTROL ADIMI ==================
void controlStep(float dt) {
  float accAngle, accNorm;
  if (!readIMU(accAngle, rate, accNorm)) {
    if (running) stopRobot("MPU okunamadi");
    return;
  }
  rateF += RATE_LPF * (rate - rateF);

  angle += rate * dt;
  if (fabsf(accNorm - 1.0f) < 0.15f) angle = ALPHA * angle + (1.0f - ALPHA) * accAngle;
  float a = angle - angleOffset;

  // egitim modu kazanclari
  float kp = KP * pctP * 0.01f;
  float kd = KD * pctD * 0.01f;
  float ki = KI * pctI * 0.01f;

  if (!running) {
    if (fabsf(a) < START_ANGLE && fabsf(rateF) < START_RATE) {
      if (uprightSince == 0) uprightSince = millis();
      if (millis() - uprightSince >= START_HOLD_MS) {
        resetControl();
        motorsEnable(true);
        running = true;
        startMs = millis();
        Serial.println("BASLA");
      }
    } else {
      uprightSince = 0;
    }
  } else if (fabsf(a) > FALL_ANGLE) {
    stopRobot("devrildi");
  } else {
    bool releasing = (millis() - startMs) < RELEASE_MS;

    // ---- KUMANDA GIRISI ----
    bool fresh = (millis() - lastCmdMs) < CMD_TIMEOUT_MS;
    float jx = fresh ? joyX / 100.0f : 0.0f;
    float jy = fresh ? joyY / 100.0f : 0.0f;
    if (fabsf(jx) < JOY_DEADZONE) jx = 0;
    if (fabsf(jy) < JOY_DEADZONE) jy = 0;
    if (releasing) { jx = 0; jy = 0; }

    // ---- RAMPALAR ----
    float vTarget = jy * MAX_DRIVE_MS * STEPS_PER_M;
    float dv = DRIVE_ACC_MS2 * STEPS_PER_M * dt;
    vCmd += constrain(vTarget - vCmd, -dv, dv);
    float ds = STEER_RATE * dt;
    steer += constrain(jx * MAX_STEER * STEER_SIGN - steer, -ds, ds);

    // ---- HIZ TAHMINI ----
    float est = motorSpeed + RATE_COMP * rateF;
    estSpeed = 0.95f * estSpeed + 0.05f * est;

    // ---- DURUM MAKINESI ----
    if (jy != 0.0f) {
      mode = DRIVE;
    } else if (mode == DRIVE) {
      mode = STOPPING;
    } else if (mode == STOPPING) {
      if (vCmd == 0.0f && fabsf(estSpeed) < STOP_SPEED_MS * STEPS_PER_M) mode = HOLD;
    }

    // ---- KONUM: referans yola gore hata ----
    wheelPos += (motorSpeed - vCmd) * dt;
    if (releasing) { wheelPos = 0; iAng = 0; }
    float rebase = REBASE_M * STEPS_PER_M;
    wheelPos = constrain(wheelPos, -rebase, rebase);

    // ---- I TERIMI (derece cinsinden birikir: I degisince sicrama olmaz) ----
    bool calm = (mode == HOLD) && !releasing &&
                fabsf(wheelPos) < I_ZONE_M * STEPS_PER_M &&
                fabsf(estSpeed) < I_SPEED_MS * STEPS_PER_M;
    if (calm) {
      iAng += ki * wheelPos * dt;
      iAng = constrain(iAng, -MAX_I_ANG, MAX_I_ANG);
    }

    // ---- DIS DONGU -> hedef aci ----
    float pTerm = constrain(KX * wheelPos, -MAX_POS_ANG, MAX_POS_ANG);
    float tRaw  = -(KV * (estSpeed - vCmd) + pTerm + iAng);
    targetAngle = constrain(tRaw, -MAX_TARGET_ANG, MAX_TARGET_ANG);

    // ---- IC DONGU: P (aci) + D (gyro) -> ivme -> hiz ----
    float accel = kp * (a - targetAngle) + kd * rateF;
    accel = constrain(accel, -MAX_ACCEL, MAX_ACCEL);
    motorSpeed = constrain(motorSpeed + accel * dt, -MAX_SPEED, MAX_SPEED);

    setSpeeds(motorSpeed - steer, motorSpeed + steer);

    // ---- KALDIRMA ALGILAMA ----
    if (fabsf(motorSpeed) >= MAX_SPEED * 0.9f) {
      if (satSince == 0) satSince = millis();
      if (millis() - satSince >= LIFT_MS) stopRobot("kaldirildi / kontrol kaybi");
    } else {
      satSince = 0;
    }
  }

  teleAngle = a; teleTarget = targetAngle;
  teleSpeed = motorSpeed / STEPS_PER_M; teleRunning = running; teleMode = mode;
}

void controlTask(void *) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t prevUs = micros();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(LOOP_MS));
    uint32_t now = micros();
    float dt = (now - prevUs) * 1e-6f;
    prevUs = now;
    if (dt <= 0.0f) continue;
    if (dt > 0.02f) dt = 0.02f;
    controlStep(dt);
  }
}

// ================== WEB ARAYUZU ==================
const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>Denge Robotu</title>
<style>
html,body{margin:0;height:100%;background:#111;color:#eee;font-family:sans-serif;
  touch-action:none;overflow:hidden;user-select:none;-webkit-user-select:none}
#s{position:fixed;top:10px;left:0;right:110px;padding-left:12px;font-size:14px}
#tb{position:fixed;top:6px;right:8px;padding:8px 10px;border:0;border-radius:8px;
  background:#333;color:#eee;font-weight:bold;font-size:13px}
body.tr #tb{background:#c9822b}
#j{position:fixed;left:50%;top:55%;transform:translate(-50%,-50%);width:72vmin;height:72vmin;
  border-radius:50%;background:#1d1d1d;border:3px solid #444;transition:all .25s}
body.tr #j{top:25%;width:34vh;height:34vh;max-width:70vw;max-height:70vw}
#k{position:absolute;left:50%;top:50%;width:32%;height:32%;margin:-16% 0 0 -16%;
  border-radius:50%;background:#2a9d6f;box-shadow:0 0 12px #000}
#pn{display:none;position:fixed;left:0;right:0;bottom:0;height:52%;background:#181818;
  border-top:2px solid #333}
body.tr #pn{display:flex;flex-direction:column;align-items:center;justify-content:space-evenly}
#gw{width:94%;position:relative}
#gc{width:100%;height:22vh;background:#0c0c0c;border:1px solid #333;border-radius:6px;display:block}
#gi{position:absolute;top:4px;left:8px;font-size:13px}
#gi .a{color:#4c8}#gi .t{color:#f0a040}
.row{display:flex;justify-content:space-evenly;width:100%}
.kn{display:flex;flex-direction:column;align-items:center;width:30%}
.d{position:relative;width:18vmin;height:18vmin;max-width:105px;max-height:105px;border-radius:50%;
  background:conic-gradient(from -135deg,#3a6 0deg,#3a6 135deg,#c63 135deg,#c63 270deg,transparent 270deg);
  padding:5px;box-sizing:border-box}
.d i{position:absolute;inset:5px;border-radius:50%;background:radial-gradient(circle at 35% 30%,#555,#222)}
.m{position:absolute;left:50%;top:9%;width:4px;height:36%;margin-left:-2px;background:#f0b44c;
  border-radius:2px;transform-origin:50% 114%}
.kn b{margin-top:4px;font-size:17px}
.kn span{font-size:12px;color:#aaa;text-align:center}
#rs{padding:7px 28px;border:0;border-radius:8px;background:#b33;color:#fff;font-weight:bold}
</style></head><body>
<div id="s">Baglaniyor...</div>
<button id="tb">EGITIM MODU</button>
<div id="j"><div id="k"></div></div>
<div id="pn">
  <div id="gw"><canvas id="gc"></canvas>
    <div id="gi"><span class="a">&#9632; aci</span> &nbsp;<span class="t">&#9632; hedef</span> &nbsp;
      salinim: <b id="rm">-</b></div></div>
  <div class="row">
    <div class="kn" id="kP"><div class="d"><i></i><div class="m"></div></div><b>P</b><span></span></div>
    <div class="kn" id="kI"><div class="d"><i></i><div class="m"></div></div><b>I</b><span></span></div>
    <div class="kn" id="kD"><div class="d"><i></i><div class="m"></div></div><b>D</b><span></span></div>
  </div>
  <button id="rs">RESET</button>
</div>
<script>
let ws, x=0, y=0, last=0, act=false;
const S=document.getElementById('s'), J=document.getElementById('j'), K=document.getElementById('k');
const LIM={P:[85,250],I:[0,400],D:[60,250]};      // sol uc / sag uc (orta = 100)
let T={P:0,I:0,D:0}, B={P:0,I:0,D:0}, gTimer=null;
const N=150, HA=[], HT=[];                          // grafik: son 6 sn (25 Hz)

function val(n){ const [lo,hi]=LIM[n], t=T[n];
  return Math.round(t<0 ? 100+t*(100-lo) : 100+t*(hi-100)); }
function posOf(n,v){ const [lo,hi]=LIM[n];
  return v<100 ? -(100-v)/(100-lo) : (v-100)/(hi-100); }

function con(){
  ws=new WebSocket('ws://192.168.4.1/ws');
  ws.onopen =()=>{S.textContent='Bagli'};
  ws.onclose=()=>{S.textContent='Baglanti koptu, yeniden baglaniyor...';setTimeout(con,500)};
  ws.onmessage=e=>{
    const t=e.data;
    if(t.startsWith('T,')){
      const v=t.split(','); HA.push(+v[1]); HT.push(+v[2]);
      if(HA.length>N){HA.shift();HT.shift();}
    } else if(t.startsWith('B,')){
      const v=t.split(',');
      B.P=+v[1];B.I=+v[2];B.D=+v[3];
      T.P=posOf('P',+v[4]);T.I=posOf('I',+v[5]);T.D=posOf('D',+v[6]);
      ['P','I','D'].forEach(drawKnob);
    } else S.textContent=t;
  };
}
con();

// ---- joystick ----
function send(){ if(ws&&ws.readyState===1){ ws.send(new Int8Array([x,y])); last=Date.now(); } }
function mv(e){
  const r=J.getBoundingClientRect(), R=r.width/2, m=R*0.68;
  let dx=e.clientX-r.left-R, dy=e.clientY-r.top-R;
  const d=Math.hypot(dx,dy); if(d>m){dx*=m/d;dy*=m/d;}
  K.style.transform='translate('+dx+'px,'+dy+'px)';
  x=Math.round(dx/m*100); y=Math.round(-dy/m*100);
}
J.addEventListener('pointerdown',e=>{act=true;J.setPointerCapture(e.pointerId);mv(e);send();});
J.addEventListener('pointermove',e=>{if(act)mv(e);});
function up(){act=false;x=0;y=0;K.style.transform='';send();}
J.addEventListener('pointerup',up); J.addEventListener('pointercancel',up);
setInterval(()=>{ if(act || Date.now()-last>200) send(); },50);

// ---- canli grafik ----
const C=document.getElementById('gc'), X=C.getContext('2d'), RM=document.getElementById('rm');
function drawGraph(){
  requestAnimationFrame(drawGraph);
  if(!document.body.classList.contains('tr')) return;
  const w=C.width=C.clientWidth*devicePixelRatio, h=C.height=C.clientHeight*devicePixelRatio;
  const R=5, sy=v=>h/2-Math.max(-R,Math.min(R,v))/R*(h/2-4);   // +-5 derece olcek
  X.clearRect(0,0,w,h);
  X.strokeStyle='#2a2a2a'; X.lineWidth=1;
  [-4,-2,2,4].forEach(g=>{X.beginPath();X.moveTo(0,sy(g));X.lineTo(w,sy(g));X.stroke();});
  X.strokeStyle='#555'; X.beginPath(); X.moveTo(0,sy(0)); X.lineTo(w,sy(0)); X.stroke();
  const line=(arr,col)=>{ X.strokeStyle=col; X.lineWidth=2*devicePixelRatio; X.beginPath();
    arr.forEach((v,i)=>{ const px=i/(N-1)*w; i?X.lineTo(px,sy(v)):X.moveTo(px,sy(v)); }); X.stroke(); };
  line(HT,'#f0a040'); line(HA,'#4c8');
  const n=Math.min(50,HA.length);                                // son 2 sn salinim (RMS)
  if(n>5){ const s=HA.slice(-n), m=s.reduce((a,b)=>a+b,0)/n;
    RM.textContent='±'+Math.sqrt(s.reduce((a,b)=>a+(b-m)*(b-m),0)/n).toFixed(2)+'°'; }
}
drawGraph();

// ---- egitim modu: 270 derece potansiyometreler (100% = yukari) ----
document.getElementById('tb').onclick=()=>document.body.classList.toggle('tr');
function fmt(v){ return v>=100?v.toFixed(0):(v>=1?v.toFixed(2):v.toExponential(2)); }
function drawKnob(n){
  const el=document.getElementById('k'+n), v=val(n);
  el.querySelector('.m').style.transform='rotate('+(T[n]*135)+'deg)';
  el.querySelector('span').innerHTML=v+'%<br>'+(B[n]?fmt(B[n]*v/100):'');
}
function sendGains(){
  clearTimeout(gTimer);
  gTimer=setTimeout(()=>{ if(ws&&ws.readyState===1)
    ws.send('g,'+val('P')+','+val('I')+','+val('D')); },60);
}
['P','I','D'].forEach(n=>{
  const el=document.getElementById('k'+n).querySelector('.d');
  let sy=0, st=0, drag=false;
  el.addEventListener('pointerdown',e=>{drag=true;sy=e.clientY;st=T[n];el.setPointerCapture(e.pointerId);});
  el.addEventListener('pointermove',e=>{
    if(!drag) return;
    T[n]=Math.min(1,Math.max(-1,st+(sy-e.clientY)/150));   // yukari surukle = artir
    if(Math.abs(T[n])<0.03) T[n]=0;
    drawKnob(n); sendGains();
  });
  const end=()=>{drag=false;};
  el.addEventListener('pointerup',end); el.addEventListener('pointercancel',end);
  drawKnob(n);
});
document.getElementById('rs').onclick=()=>{
  T={P:0,I:0,D:0}; ['P','I','D'].forEach(drawKnob); sendGains();
};
</script></body></html>
)rawliteral";

AsyncWebServer server(80);
AsyncWebSocket ws("/ws");
DNSServer dnsServer;

void sendBase(AsyncWebSocketClient *client) {
  char buf[96];
  snprintf(buf, sizeof(buf), "B,%.1f,%.7f,%.1f,%d,%d,%d", KP, KI, KD, pctP, pctI, pctD);
  client->text(buf);
}

void onWsEvent(AsyncWebSocket *srv, AsyncWebSocketClient *client, AwsEventType type,
               void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("Kumanda baglandi (#%u)\n", client->id());
    sendBase(client);
  } else if (type == WS_EVT_DISCONNECT) {
    joyX = 0; joyY = 0;
    Serial.println("Kumanda ayrildi");
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (!(info->final && info->index == 0 && info->len == len)) return;
    if (info->opcode == WS_BINARY && len == 2) {            // joystick
      joyX = (int8_t)data[0];
      joyY = (int8_t)data[1];
      lastCmdMs = millis();
    } else if (info->opcode == WS_TEXT && len < 32) {        // egitim modu: g,P,I,D
      char b[32];
      memcpy(b, data, len); b[len] = 0;
      int p, i, d;
      if (sscanf(b, "g,%d,%d,%d", &p, &i, &d) == 3) {
        pctP = constrain(p, P_MIN, P_MAX);
        pctI = constrain(i, I_MIN, I_MAX);
        pctD = constrain(d, D_MIN, D_MAX);
        Serial.printf("PID ayari: P %d%%  I %d%%  D %d%%\n", pctP, pctI, pctD);
      }
    }
  }
}

void startWeb() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);                               // dusuk gecikme
  IPAddress ip = WiFi.softAPIP();
  Serial.printf("Wi-Fi: %s  ->  http://%s\n", AP_SSID, ip.toString().c_str());

  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(53, "*", ip);                       // captive portal

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *req) {
    req->send(200, "text/html", INDEX_HTML);
  });
  server.onNotFound([](AsyncWebServerRequest *req) {
    req->redirect("http://192.168.4.1/");
  });
  server.begin();
}

// ================== SETUP ==================
void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);
  delay(500);
  Serial.println("\n=== Denge robotu v27 (egitim modu + canli grafik) ===");

  pinMode(PIN_EN, OUTPUT);     motorsEnable(false);
  pinMode(PIN_R_STEP, OUTPUT); digitalWrite(PIN_R_STEP, LOW);
  pinMode(PIN_R_DIR, OUTPUT);
  pinMode(PIN_L_STEP, OUTPUT); digitalWrite(PIN_L_STEP, LOW);
  pinMode(PIN_L_DIR, OUTPUT);
  pinMode(PIN_MS1, OUTPUT);
  pinMode(PIN_MS2, OUTPUT);
  pinMode(PIN_MS3, OUTPUT);
  setMicrostep16();

  computeGains();

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  delay(200);
  mpuInit();

  calibrateUpright();
  angle = angleOffset;

  startWeb();

  stepTimer = timerBegin(1000000);
  timerAttachInterrupt(stepTimer, &onStepTimer);
  timerAlarm(stepTimer, 1000000 / TIMER_HZ, true, 0);

  // denge gorevi: web trafiginden yuksek oncelik
  xTaskCreate(controlTask, "denge", 4096, nullptr, 20, nullptr);
}

// ================== DUSUK ONCELIKLI ISLER ==================
void loop() {
  static uint32_t lastTele = 0, lastGraph = 0, lastClean = 0, lastSer = 0;
  uint32_t now = millis();

  dnsServer.processNextRequest();

  if (ws.count() > 0) {
    if (now - lastGraph >= 40) {                       // grafik: 25 Hz
      lastGraph = now;
      char g[32];
      snprintf(g, sizeof(g), "T,%.2f,%.2f", teleAngle, teleTarget);
      ws.textAll(g);
    }
    if (now - lastTele >= 200) {                       // durum yazisi: 5 Hz
      lastTele = now;
      char buf[80];
      snprintf(buf, sizeof(buf), "%s | aci %.1f° | hiz %.2f m/s",
               teleRunning ? MODE_NAME[teleMode] : "BEKLIYOR (dik koy)", teleAngle, teleSpeed);
      ws.textAll(buf);
    }
  }
  if (now - lastClean > 1000) { lastClean = now; ws.cleanupClients(); }

  if (now - lastSer > 100) {
    lastSer = now;
    Serial.printf("aci:%.2f,hedef:%.2f,hiz:%.0f,mod:%d\n",
                  teleAngle, teleTarget, teleSpeed * 100.0f, teleMode);
  }
  delay(5);
}
