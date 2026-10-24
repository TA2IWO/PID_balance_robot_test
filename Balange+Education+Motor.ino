/*
  ESP32-C6 Super Mini – Uzaktan kumandali denge robotu (v30)
  Denge: BalancingWii / B-ROBOT yapisi
  Kumanda: Wi-Fi AP + captive portal + WebSocket joystick
  Egitim modu: P / I / D doner potansiyometreler + RESET + canli aci grafigi
  MOTOR LAB: denge kapali; MS1-MS3, DIR, ENABLE, STEP darbesi, N adim gonderme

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
#include <atomic>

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

// ================== MOTOR LAB ==================
const float LAB_RATE_HZ   = 200.0f;   // basili tutma ve N adim gonderme hizi [darbe/sn]
const long  LAB_MAX_BATCH = 100000;   // tek seferde en fazla darbe

// ================== KUMANDA ==================
const float    MAX_DRIVE_MS   = 0.25f;
const float    DRIVE_ACC_MS2  = 0.5f;
const float    MAX_STEER      = 600.0f;
const float    STEER_RATE     = 3000.0f;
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

// ================== MOTOR LAB DURUMU ==================
volatile bool    labMode = false;     // true: denge kapali, pinler elle
volatile bool    labRun  = false;     // PULSE basili: surekli darbe
volatile long    labBatch = 0;        // N adim gonderme: kalan darbe
volatile uint8_t labMS   = 0b111;     // bit0=MS1, bit1=MS2, bit2=MS3
volatile bool    labDir  = true;      // true = ileri
volatile bool    labEn   = false;     // true = surucu aktif (EN pini LOW)
std::atomic<int> labPulseReq{0};
volatile long    labPulses = 0;
volatile float   labDeg = 0;
bool  labActive = false;
float labPhase = 0;
volatile bool reinitAngle = false;

// MS1/MS2/MS3 -> mikroadim (A4988 datasheet). 0 = tanimsiz
int microFromMS(uint8_t m) {
  switch (m) {
    case 0b000: return 1;
    case 0b001: return 2;
    case 0b010: return 4;
    case 0b011: return 8;
    case 0b111: return 16;
    default:    return 0;
  }
}

void labPulse() {
  digitalWrite(PIN_R_STEP, HIGH);
  digitalWrite(PIN_L_STEP, HIGH);
  delayMicroseconds(5);
  digitalWrite(PIN_R_STEP, LOW);
  digitalWrite(PIN_L_STEP, LOW);
  labPulses++;
  int m = microFromMS(labMS);
  if (labEn && m) labDeg += (labDir ? 1.0f : -1.0f) * 1.8f / m;
}

// ================== DURUM ==================
enum Mode { HOLD, DRIVE, STOPPING };
const char *MODE_NAME[] = { "BEKLEME", "SURUS", "DURUS" };
Mode mode = HOLD;

float angle = 0, rate = 0, rateF = 0;
float motorSpeed = 0, estSpeed = 0, targetAngle = 0;
float wheelPos = 0;
float iAng = 0;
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

// ================== KONTROL ADIMI (DENGE) ==================
void controlStep(float dt) {
  float accAngle, accNorm;
  if (!readIMU(accAngle, rate, accNorm)) {
    if (running) stopRobot("MPU okunamadi");
    return;
  }
  if (reinitAngle) { angle = accAngle; rateF = rate; reinitAngle = false; }
  rateF += RATE_LPF * (rate - rateF);

  angle += rate * dt;
  if (fabsf(accNorm - 1.0f) < 0.15f) angle = ALPHA * angle + (1.0f - ALPHA) * accAngle;
  float a = angle - angleOffset;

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

    bool fresh = (millis() - lastCmdMs) < CMD_TIMEOUT_MS;
    float jx = fresh ? joyX / 100.0f : 0.0f;
    float jy = fresh ? joyY / 100.0f : 0.0f;
    if (fabsf(jx) < JOY_DEADZONE) jx = 0;
    if (fabsf(jy) < JOY_DEADZONE) jy = 0;
    if (releasing) { jx = 0; jy = 0; }

    float vTarget = jy * MAX_DRIVE_MS * STEPS_PER_M;
    float dv = DRIVE_ACC_MS2 * STEPS_PER_M * dt;
    vCmd += constrain(vTarget - vCmd, -dv, dv);
    float ds = STEER_RATE * dt;
    steer += constrain(jx * MAX_STEER * STEER_SIGN - steer, -ds, ds);

    float est = motorSpeed + RATE_COMP * rateF;
    estSpeed = 0.95f * estSpeed + 0.05f * est;

    if (jy != 0.0f) {
      mode = DRIVE;
    } else if (mode == DRIVE) {
      mode = STOPPING;
    } else if (mode == STOPPING) {
      if (vCmd == 0.0f && fabsf(estSpeed) < STOP_SPEED_MS * STEPS_PER_M) mode = HOLD;
    }

    wheelPos += (motorSpeed - vCmd) * dt;
    if (releasing) { wheelPos = 0; iAng = 0; }
    float rebase = REBASE_M * STEPS_PER_M;
    wheelPos = constrain(wheelPos, -rebase, rebase);

    bool calm = (mode == HOLD) && !releasing &&
                fabsf(wheelPos) < I_ZONE_M * STEPS_PER_M &&
                fabsf(estSpeed) < I_SPEED_MS * STEPS_PER_M;
    if (calm) {
      iAng += ki * wheelPos * dt;
      iAng = constrain(iAng, -MAX_I_ANG, MAX_I_ANG);
    }

    float pTerm = constrain(KX * wheelPos, -MAX_POS_ANG, MAX_POS_ANG);
    float tRaw  = -(KV * (estSpeed - vCmd) + pTerm + iAng);
    targetAngle = constrain(tRaw, -MAX_TARGET_ANG, MAX_TARGET_ANG);

    float accel = kp * (a - targetAngle) + kd * rateF;
    accel = constrain(accel, -MAX_ACCEL, MAX_ACCEL);
    motorSpeed = constrain(motorSpeed + accel * dt, -MAX_SPEED, MAX_SPEED);

    setSpeeds(motorSpeed - steer, motorSpeed + steer);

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

// ================== MOTOR LAB ADIMI ==================
void labStep(float dt) {
  if (!labActive) {
    if (running) stopRobot("motor lab");
    setSpeeds(0, 0);
    labActive = true;
    labPhase = 0;
    Serial.println("MOTOR LAB: denge kapali");
  }
  digitalWrite(PIN_MS1, (labMS >> 0) & 1);
  digitalWrite(PIN_MS2, (labMS >> 1) & 1);
  digitalWrite(PIN_MS3, (labMS >> 2) & 1);
  digitalWrite(PIN_R_DIR, (labDir != INVERT_R) ? HIGH : LOW);
  digitalWrite(PIN_L_DIR, (labDir != INVERT_L) ? HIGH : LOW);
  motorsEnable(labEn);

  int n = labPulseReq.exchange(0);                    // tek dokunuslar
  if (labRun || labBatch > 0) {                       // basili tutma / N adim
    labPhase += LAB_RATE_HZ * dt;
    while (labPhase >= 1.0f) {
      labPhase -= 1.0f;
      if (labBatch > 0) { labBatch--; n++; }
      else if (labRun)  { n++; }
    }
  } else {
    labPhase = 0;
  }
  if (n > 4) n = 4;
  for (int i = 0; i < n; i++) { labPulse(); delayMicroseconds(5); }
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

    if (labMode) {
      labStep(dt);
      teleRunning = false;
      continue;
    }
    if (labActive) {                                  // laboratuvardan cikis
      labActive = false;
      labRun = false;
      labBatch = 0;
      setMicrostep16();
      motorsEnable(false);
      reinitAngle = true;
      uprightSince = 0;
      Serial.println("MOTOR LAB kapandi: denge modu (1/16)");
    }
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
#s{position:fixed;top:10px;left:0;right:200px;padding-left:12px;font-size:14px}
.hb{position:fixed;top:6px;padding:8px 10px;border:0;border-radius:8px;
  background:#333;color:#eee;font-weight:bold;font-size:13px}
#tb{right:8px} #lb{right:112px}
body.tr #tb{background:#c9822b} body.lab #lb{background:#3a7bd5}
body.lab #tb{display:none}
#j{position:fixed;left:50%;top:55%;transform:translate(-50%,-50%);width:72vmin;height:72vmin;
  border-radius:50%;background:#1d1d1d;border:3px solid #444;transition:all .25s}
body.tr #j{top:25%;width:34vh;height:34vh;max-width:70vw;max-height:70vw}
#k{position:absolute;left:50%;top:50%;width:32%;height:32%;margin:-16% 0 0 -16%;
  border-radius:50%;background:#2a9d6f;box-shadow:0 0 12px #000}
#pn{display:none;position:fixed;left:0;right:0;bottom:0;height:52%;background:#181818;
  border-top:2px solid #333}
body.tr #pn{display:flex;flex-direction:column;align-items:center;justify-content:space-evenly}
body.lab #j, body.lab #pn{display:none !important}
#gw{width:94%;position:relative}
#gc{width:100%;height:22vh;background:#0c0c0c;border:1px solid #333;border-radius:6px;display:block}
#gi{position:absolute;top:4px;left:8px;font-size:13px}
#gi .a{color:#4c8}#gi .t{color:#f0a040}
.row{display:flex;justify-content:space-evenly;width:100%}
.kn{display:flex;flex-direction:column;align-items:center;width:30%}
.d{position:relative;width:18vmin;height:18vmin;max-width:105px;max-height:105px;border-radius:50%;
  background:conic-gradient(from -135deg,#3a6 0deg,#3a6 135deg,#c63 135deg,#c63 270deg,transparent 270deg);
  padding:5px;box-sizing:border-box}
.d i{position:absolute;inset:5px;border-radius:50%;background:radial-gradient(circle at 35% 30%,#555,#222);
  pointer-events:none}
.m{position:absolute;left:50%;top:9%;width:4px;height:36%;margin-left:-2px;background:#f0b44c;
  border-radius:2px;transform-origin:50% 114%;pointer-events:none}
.kn b{margin-top:4px;font-size:17px}
.kn span{font-size:12px;color:#aaa;text-align:center}
#rs{padding:7px 28px;border:0;border-radius:8px;background:#b33;color:#fff;font-weight:bold}
/* ---- MOTOR LAB ---- */
#lp{display:none;position:fixed;top:48px;left:0;right:0;bottom:0;overflow-y:auto;
  touch-action:pan-y;padding:0 12px 16px;box-sizing:border-box}
body.lab #lp{display:block}
#lp h3{margin:6px 0 2px;font-size:17px}
.note{color:#f0a040;font-size:13px;margin-bottom:8px}
.sec{color:#aaa;font-size:12px;margin:12px 0 6px;letter-spacing:1px}
.tg{display:flex;gap:8px}
.tg button{flex:1;padding:12px 4px;border:0;border-radius:8px;font-weight:bold;font-size:14px;
  color:#fff;background:#3a3a3a;line-height:1.3}
.tg button.on{background:#2a9d6f}
.tg button.warn{background:#8a2f2f}
.big{font-size:22px;font-weight:bold;margin-top:10px}
.small{font-size:13px;color:#aaa}
table{width:100%;border-collapse:collapse;margin-top:8px;font-size:13px}
td,th{border:1px solid #333;padding:4px;text-align:center}
tr.hl td{background:#24543f;color:#fff;font-weight:bold}
#pl{width:100%;margin-top:12px;padding:22px 0;border:0;border-radius:12px;font-size:20px;
  font-weight:bold;color:#111;background:#f0b44c}
#pl.act{background:#ffd27a}
.bt{display:flex;gap:8px;margin-top:12px}
#nc{flex:1;min-width:0;font-size:18px;padding:10px;border-radius:8px;border:1px solid #555;
  background:#222;color:#eee;user-select:text;-webkit-user-select:text;touch-action:manipulation}
#ns{padding:0 18px;border:0;border-radius:8px;background:#3a7bd5;color:#fff;font-weight:bold;font-size:15px}
#ns.stop{background:#b33}
#cnt{margin-top:12px;font-size:15px}
#zc{margin-top:6px;padding:6px 14px;border:0;border-radius:6px;background:#444;color:#eee}
</style></head><body>
<div id="s">Baglaniyor...</div>
<button class="hb" id="lb">MOTOR LAB</button>
<button class="hb" id="tb">EGITIM MODU</button>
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

<div id="lp">
  <h3>A4988 / Step Motor Laboratuvari</h3>
  <div class="note">Denge kontrolu KAPALI. Robotu yatir veya tekerleri havada tut.</div>

  <div class="sec">MIKROADIM - MS PINLERI</div>
  <div class="tg">
    <button id="m0">MS1</button><button id="m1">MS2</button><button id="m2">MS3</button>
  </div>
  <div class="big" id="res">-</div>
  <div class="small" id="resd">-</div>
  <table>
    <tr><th>MS1</th><th>MS2</th><th>MS3</th><th>Mod</th><th>adim/tur</th></tr>
    <tr id="r0"><td>L</td><td>L</td><td>L</td><td>Tam adim</td><td>200</td></tr>
    <tr id="r1"><td>H</td><td>L</td><td>L</td><td>1/2</td><td>400</td></tr>
    <tr id="r2"><td>L</td><td>H</td><td>L</td><td>1/4</td><td>800</td></tr>
    <tr id="r3"><td>H</td><td>H</td><td>L</td><td>1/8</td><td>1600</td></tr>
    <tr id="r7"><td>H</td><td>H</td><td>H</td><td>1/16</td><td>3200</td></tr>
  </table>

  <div class="sec">YON VE SURUCU</div>
  <div class="tg"><button id="dr">DIR</button><button id="en">ENABLE</button></div>
  <div class="small" id="pins" style="margin-top:6px">-</div>

  <div class="sec">STEP PINI</div>
  <button id="pl">PULSE</button>
  <div class="small" style="margin-top:4px">Dokun = 1 darbe &nbsp;|&nbsp; Basili tut = 200 darbe/sn</div>

  <div class="bt">
    <input id="nc" type="number" inputmode="numeric" pattern="[0-9]*" min="1" max="100000"
           placeholder="Adim sayisi">
    <button id="ns">GONDER</button>
  </div>
  <div class="small" id="nsi" style="margin-top:4px">&nbsp;</div>

  <div id="cnt">-</div>
  <button id="zc">Sayaci sifirla</button>
</div>

<script>
let ws, x=0, y=0, last=0, act=false;
const $=id=>document.getElementById(id);
const S=$('s'), J=$('j'), K=$('k');
const LIM={P:[85,250],I:[0,400],D:[60,250]};
let R={P:0,I:0,D:0}, B={P:0,I:0,D:0}, gTimer=null;
const N=150, HA=[], HT=[];
let LB={lab:0, ms:7, dir:1, en:0, p:0, deg:0, rem:0};
const RATE=200;

function pos(n){ return Math.abs(R[n])<0.04 ? 0 : R[n]; }
function val(n){ const [lo,hi]=LIM[n], t=pos(n);
  return Math.round(t<0 ? 100+t*(100-lo) : 100+t*(hi-100)); }
function posOf(n,v){ const [lo,hi]=LIM[n];
  return v<100 ? -(100-v)/(100-lo) : (v-100)/(hi-100); }
function sendT(s){ if(ws&&ws.readyState===1) ws.send(s); }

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
      R.P=posOf('P',+v[4]);R.I=posOf('I',+v[5]);R.D=posOf('D',+v[6]);
      ['P','I','D'].forEach(drawKnob);
    } else if(t.startsWith('Q,')){
      const v=t.split(',');
      LB={lab:+v[1], ms:+v[2], dir:+v[3], en:+v[4], p:+v[5], deg:+v[6], rem:+v[7]};
      document.body.classList.toggle('lab', LB.lab===1);
      drawLab();
    } else S.textContent=t;
  };
}
con();

// ---- joystick ----
function send(){ if(ws&&ws.readyState===1){ ws.send(new Int8Array([x,y])); last=Date.now(); } }
function mv(e){
  const r=J.getBoundingClientRect(), Rr=r.width/2, m=Rr*0.68;
  let dx=e.clientX-r.left-Rr, dy=e.clientY-r.top-Rr;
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
const C=$('gc'), X=C.getContext('2d'), RM=$('rm');
function drawGraph(){
  requestAnimationFrame(drawGraph);
  if(!document.body.classList.contains('tr') || document.body.classList.contains('lab')) return;
  const w=C.width=C.clientWidth*devicePixelRatio, h=C.height=C.clientHeight*devicePixelRatio;
  const SC=5, sy=v=>h/2-Math.max(-SC,Math.min(SC,v))/SC*(h/2-4);
  X.clearRect(0,0,w,h);
  X.strokeStyle='#2a2a2a'; X.lineWidth=1;
  [-4,-2,2,4].forEach(g=>{X.beginPath();X.moveTo(0,sy(g));X.lineTo(w,sy(g));X.stroke();});
  X.strokeStyle='#555'; X.beginPath(); X.moveTo(0,sy(0)); X.lineTo(w,sy(0)); X.stroke();
  const line=(arr,col)=>{ X.strokeStyle=col; X.lineWidth=2*devicePixelRatio; X.beginPath();
    arr.forEach((v,i)=>{ const px=i/(N-1)*w; i?X.lineTo(px,sy(v)):X.moveTo(px,sy(v)); }); X.stroke(); };
  line(HT,'#f0a040'); line(HA,'#4c8');
  const n=Math.min(50,HA.length);
  if(n>5){ const s=HA.slice(-n), m=s.reduce((a,b)=>a+b,0)/n;
    RM.textContent='±'+Math.sqrt(s.reduce((a,b)=>a+(b-m)*(b-m),0)/n).toFixed(2)+'°'; }
}
drawGraph();

// ---- egitim modu: 270 derece doner potansiyometreler ----
$('tb').onclick=()=>document.body.classList.toggle('tr');
function fmt(v){ return v>=100?v.toFixed(0):(v>=1?v.toFixed(2):v.toExponential(2)); }
function drawKnob(n){
  const el=$('k'+n), v=val(n);
  el.querySelector('.m').style.transform='rotate('+(pos(n)*135)+'deg)';
  el.querySelector('span').innerHTML=v+'%<br>'+(B[n]?fmt(B[n]*v/100):'');
}
function sendGains(){
  clearTimeout(gTimer);
  gTimer=setTimeout(()=>sendT('g,'+val('P')+','+val('I')+','+val('D')),60);
}
function fingerAngle(e,el){
  const r=el.getBoundingClientRect();
  const dx=e.clientX-(r.left+r.width/2), dy=e.clientY-(r.top+r.height/2);
  return { a:Math.atan2(dx,-dy)*180/Math.PI, d:Math.hypot(dx,dy) };
}
['P','I','D'].forEach(n=>{
  const el=$('k'+n).querySelector('.d');
  let prev=0, drag=false;
  el.addEventListener('pointerdown',e=>{drag=true; prev=fingerAngle(e,el).a; el.setPointerCapture(e.pointerId);});
  el.addEventListener('pointermove',e=>{
    if(!drag) return;
    const f=fingerAngle(e,el);
    if(f.d<10) return;
    let da=f.a-prev; if(da>180) da-=360; if(da<-180) da+=360;
    prev=f.a;
    R[n]=Math.min(1,Math.max(-1,R[n]+da/135));
    drawKnob(n); sendGains();
  });
  const end=()=>{drag=false; R[n]=pos(n); drawKnob(n);};
  el.addEventListener('pointerup',end); el.addEventListener('pointercancel',end);
  drawKnob(n);
});
$('rs').onclick=()=>{ R={P:0,I:0,D:0}; ['P','I','D'].forEach(drawKnob); sendGains(); };

// ---- MOTOR LAB ----
const MICRO={0:1,1:2,2:4,3:8,7:16};
$('lb').onclick=()=>{
  const on=!document.body.classList.contains('lab');
  document.body.classList.toggle('lab',on);
  if(on) document.body.classList.remove('tr');
  sendT('L,'+(on?1:0));
};
[0,1,2].forEach(i=>{
  $('m'+i).onclick=()=>{
    LB.ms^=(1<<i); drawLab();
    sendT('M,'+(LB.ms&1)+','+((LB.ms>>1)&1)+','+((LB.ms>>2)&1));
  };
});
$('dr').onclick=()=>{ LB.dir^=1; drawLab(); sendT('R,'+LB.dir); };
$('en').onclick=()=>{ LB.en^=1;  drawLab(); sendT('E,'+LB.en); };
$('zc').onclick=()=>sendT('Z');

let holdT=null;
const pl=$('pl');
pl.addEventListener('pointerdown',e=>{
  pl.setPointerCapture(e.pointerId); pl.classList.add('act'); sendT('S');
  holdT=setTimeout(()=>{ sendT('C,1'); holdT=null; },400);
});
function plEnd(){ pl.classList.remove('act'); if(holdT){clearTimeout(holdT);holdT=null;} sendT('C,0'); }
pl.addEventListener('pointerup',plEnd); pl.addEventListener('pointercancel',plEnd);

// N adim gonderme
const nc=$('nc'), ns=$('ns');
function sendBatch(){
  if(LB.rem>0){ sendT('N,0'); return; }                  // calisiyorsa: DUR
  const v=parseInt(nc.value,10);
  if(!(v>0)) { nc.focus(); return; }
  sendT('N,'+Math.min(v,100000));
  LB.rem=Math.min(v,100000); drawLab();
  nc.blur();
}
ns.onclick=sendBatch;
nc.addEventListener('keydown',e=>{ if(e.key==='Enter') sendBatch(); });
nc.addEventListener('input',drawLab);

function drawLab(){
  for(let i=0;i<3;i++){
    const on=(LB.ms>>i)&1, b=$('m'+i);
    b.className=on?'on':''; b.innerHTML='MS'+(i+1)+'<br>'+(on?'HIGH':'LOW');
  }
  const m=MICRO[LB.ms];
  [0,1,2,3,7].forEach(k=>$('r'+k).className=(k===LB.ms?'hl':''));
  if(m){
    $('res').textContent=(m===1?'Tam adim':'1/'+m+' adim');
    $('resd').textContent=(200*m)+' adim/tur  ·  '+(1.8/m).toFixed(4).replace(/0+$/,'').replace(/\.$/,'')+'° / darbe';
  } else {
    $('res').textContent='Tanimsiz kombinasyon';
    $('resd').textContent="Bu MS kombinasyonu A4988 datasheet'inde tanimli degil";
  }
  const dr=$('dr'), en=$('en');
  dr.className=LB.dir?'on':''; dr.innerHTML='DIR<br>'+(LB.dir?'ILERI':'GERI');
  en.className=LB.en?'on':'warn'; en.innerHTML='ENABLE<br>'+(LB.en?'ACIK':'KAPALI');
  $('pins').textContent='EN pini: '+(LB.en?'LOW (surucu aktif)':'HIGH (surucu kapali)')+
    '  ·  A4988\'de EN aktif-LOW\'dur';

  // N adim: buton durumu ve onizleme
  if(LB.rem>0){
    ns.textContent='DUR'; ns.className='stop';
    $('nsi').textContent='Kalan: '+LB.rem+' darbe (~'+(LB.rem/RATE).toFixed(1)+' sn)';
  } else {
    ns.textContent='GONDER'; ns.className='';
    const v=parseInt(nc.value,10);
    if(v>0 && m){
      const deg=v*1.8/m;
      $('nsi').textContent='= '+deg.toFixed(2).replace(/\.?0+$/,'')+'°  ('+(deg/360).toFixed(3).replace(/\.?0+$/,'')+
        ' tur)  ·  ~'+(v/RATE).toFixed(1)+' sn';
    } else $('nsi').innerHTML='&nbsp;';
  }

  $('cnt').innerHTML='Darbe: <b>'+LB.p+'</b> &nbsp;·&nbsp; Motor donusu: <b>'+LB.deg.toFixed(2)+'°</b>'+
    (LB.en?'':'<br><span style="color:#e66">EN kapali: surucu darbeleri yok sayar, motor donmez</span>');
}
drawLab();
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

void handleText(char *b) {
  int p, i, d;
  long n;
  switch (b[0]) {
    case 'g':                                         // egitim modu: g,P,I,D
      if (sscanf(b, "g,%d,%d,%d", &p, &i, &d) == 3) {
        pctP = constrain(p, P_MIN, P_MAX);
        pctI = constrain(i, I_MIN, I_MAX);
        pctD = constrain(d, D_MIN, D_MAX);
        Serial.printf("PID ayari: P %d%%  I %d%%  D %d%%\n", pctP, pctI, pctD);
      }
      break;
    case 'L':                                         // motor lab ac/kapa
      if (b[2] == '1') {
        labMS = 0b111; labDir = true; labEn = false; labRun = false; labBatch = 0;
        labMode = true;
      } else {
        labRun = false; labBatch = 0;
        labMode = false;
      }
      break;
    case 'M':                                         // M,ms1,ms2,ms3
      if (sscanf(b, "M,%d,%d,%d", &p, &i, &d) == 3)
        labMS = (p ? 1 : 0) | (i ? 2 : 0) | (d ? 4 : 0);
      break;
    case 'R': labDir = (b[2] == '1'); break;          // DIR
    case 'E': labEn  = (b[2] == '1'); break;          // ENABLE
    case 'S': if (labMode) labPulseReq++; break;      // tek darbe
    case 'C': labRun = labMode && (b[2] == '1'); break; // surekli darbe
    case 'N':                                         // N,adet  (0 = durdur)
      if (labMode && sscanf(b, "N,%ld", &n) == 1) {
        labBatch = constrain(n, 0L, LAB_MAX_BATCH);
        Serial.printf("N adim: %ld darbe\n", (long)labBatch);
      }
      break;
    case 'Z': labPulses = 0; labDeg = 0; break;       // sayac sifirla
  }
}

void onWsEvent(AsyncWebSocket *srv, AsyncWebSocketClient *client, AwsEventType type,
               void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    Serial.printf("Kumanda baglandi (#%u)\n", client->id());
    sendBase(client);
  } else if (type == WS_EVT_DISCONNECT) {
    joyX = 0; joyY = 0;
    labRun = false; labBatch = 0;                     // baglanti koptu: darbeleri durdur
    Serial.println("Kumanda ayrildi");
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (!(info->final && info->index == 0 && info->len == len)) return;
    if (info->opcode == WS_BINARY && len == 2) {            // joystick
      joyX = (int8_t)data[0];
      joyY = (int8_t)data[1];
      lastCmdMs = millis();
    } else if (info->opcode == WS_TEXT && len < 32) {
      char b[32];
      memcpy(b, data, len); b[len] = 0;
      handleText(b);
    }
  }
}

void startWeb() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.setSleep(false);
  IPAddress ip = WiFi.softAPIP();
  Serial.printf("Wi-Fi: %s  ->  http://%s\n", AP_SSID, ip.toString().c_str());

  dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
  dnsServer.start(53, "*", ip);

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
  Serial.println("\n=== Denge robotu v30 (egitim modu + motor lab) ===");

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

  xTaskCreate(controlTask, "denge", 4096, nullptr, 20, nullptr);
}

// ================== DUSUK ONCELIKLI ISLER ==================
void loop() {
  static uint32_t lastTele = 0, lastGraph = 0, lastClean = 0, lastSer = 0;
  uint32_t now = millis();

  dnsServer.processNextRequest();

  if (ws.count() > 0) {
    if (!labMode && now - lastGraph >= 40) {           // grafik: 25 Hz
      lastGraph = now;
      char g[32];
      snprintf(g, sizeof(g), "T,%.2f,%.2f", teleAngle, teleTarget);
      ws.textAll(g);
    }
    if (now - lastTele >= 200) {                       // durum: 5 Hz
      lastTele = now;
      char buf[80];
      if (labMode) {
        snprintf(buf, sizeof(buf), "MOTOR LAB | denge kapali");
      } else {
        snprintf(buf, sizeof(buf), "%s | aci %.1f° | hiz %.2f m/s",
                 teleRunning ? MODE_NAME[teleMode] : "BEKLIYOR (dik koy)", teleAngle, teleSpeed);
      }
      ws.textAll(buf);
      char q[80];                                      // motor lab durumu
      snprintf(q, sizeof(q), "Q,%d,%d,%d,%d,%ld,%.2f,%ld",
               labMode ? 1 : 0, labMS, labDir ? 1 : 0, labEn ? 1 : 0,
               labPulses, labDeg, (long)labBatch);
      ws.textAll(q);
    }
  }
  if (now - lastClean > 1000) { lastClean = now; ws.cleanupClients(); }

  if (now - lastSer > 100) {
    lastSer = now;
    if (!labMode)
      Serial.printf("aci:%.2f,hedef:%.2f,hiz:%.0f,mod:%d\n",
                    teleAngle, teleTarget, teleSpeed * 100.0f, teleMode);
  }
  delay(5);
}
