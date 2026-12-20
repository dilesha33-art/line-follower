/*
  ESP32-S3  |  2x N20 motor with encoder  |  TB6612FNG  |  Live PID tuning web UI
  ---------------------------------------------------------------------------
  - No extra libraries needed (only the ESP32 Arduino core, v2.x or v3.x).
  - Tries your home WiFi first; if that fails it starts its own hotspot.
  - Open the page:   http://<ip shown in Serial Monitor>   or   http://esp32-pid.local
                     Hotspot mode:  WiFi "ESP32S3-PID" / pass "12345678"  ->  http://192.168.4.1
  - PID loop runs in its own FreeRTOS task (50 Hz) so the web server never disturbs it.
  - Speed unit = RPM of the OUTPUT shaft, motor output = -100..+100 %.

  Arduino IDE board settings:
     Board: "ESP32S3 Dev Module"     USB CDC On Boot: "Enabled" (for Serial Monitor)
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"

// =====================================================================
//                         USER CONFIGURATION
// =====================================================================
// --- WiFi -------------------------------------------------------------
const char* STA_SSID = "SLT-Fiber-2.4G_5398";          // your home WiFi name
const char* STA_PASS = "dark5697";      // your home WiFi password
const uint32_t STA_TIMEOUT_MS = 12000;       // give up after this long -> start hotspot
const char* AP_SSID  = "ESP32S3-PID";        // hotspot name (fallback)
const char* AP_PASS  = "12345678";           // hotspot password (min 8 chars)
const char* HOSTNAME = "esp32-pid";          // http://esp32-pid.local

// --- Pins (TB6612FNG) -----------------------------------------------
const int PIN_PWM[2]  = {4, 7};              // PWMA, PWMB
const int PIN_IN1[2]  = {5, 15};             // AIN1, BIN1
const int PIN_IN2[2]  = {6, 16};             // AIN2, BIN2
const int PIN_STBY    = 8;                   // STBY
// Encoder pins are NOT const on purpose: they are read inside an interrupt (must live in RAM)
static int PIN_ENC_A[2] = {9, 11};           // M1 A, M2 A
static int PIN_ENC_B[2] = {10, 12};          // M1 B, M2 B

// --- Control ----------------------------------------------------------
const uint32_t PWM_FREQ   = 20000;           // 20 kHz = silent
const uint8_t  PWM_BITS   = 10;              // 0..1023
const uint32_t CONTROL_PERIOD_MS = 20;       // PID loop = 50 Hz
const uint32_t WATCHDOG_MS = 3000;           // stop motors if the web page is not talking for this long (0 = disabled)

// --- Status LED (onboard RGB LED of the ESP32-S3 DevKit) ---------------
//   RED blinking  = connecting to home WiFi (also if the home WiFi is lost later)
//   GREEN (20 s)  = connected to home WiFi, or a phone/PC joined the hotspot; then
//                   LED turns off (home WiFi) / goes back to blue blinking (hotspot)
//   BLUE blinking = hotspot is open (home WiFi failed, own hotspot is running)
#ifdef RGB_BUILTIN
  #define LED_PIN RGB_BUILTIN
#else
  #define LED_PIN 48                         // GPIO 48 on most boards, some boards use 38
#endif
const uint8_t  LED_LEVEL = 40;               // brightness 0..255 (onboard LED is very bright)
const uint32_t LED_GREEN_MS = 20000;         // how long green stays on after connecting
uint32_t ledGreenUntil = 0;

bool staWasConnected = false;
void led(bool r, bool g, bool b) {
  static int8_t last = -1;                            // only write when the colour changes
  int8_t code = (r ? 1 : 0) | (g ? 2 : 0) | (b ? 4 : 0);
  if (code == last) return;
  last = code;
  neopixelWrite(LED_PIN, r ? LED_LEVEL : 0, g ? LED_LEVEL : 0, b ? LED_LEVEL : 0);
}

// =====================================================================
//                              DATA
// =====================================================================
// =====================================================================
//               AUTO-TUNER (step-response identification)
// =====================================================================
// Step 1: motor runs at the test duty -> measures gain, time constant and delay.
// Step 2: motor runs at half/75 % duty -> measures the deadband.
// Result: PI gains (IMC / lambda tuning) + Min PWM. Kd and Kf are set to 0.
// BEGIN_AUTOTUNE
struct AutoTuner {
  static const int N = 400;                         // max 8 s of samples per step (50 Hz)
  enum { IDLE = 0, SETTLE = 1, STEP1 = 2, STEP2 = 3, DONE = 4, FAILED = 5 };
  enum { E_NONE = 0, E_NOMOVE = 1, E_NEG = 2, E_NOSETTLE = 3, E_FIT = 4, E_ABORT = 5, E_DEADBAND = 6 };

  volatile uint8_t state = IDLE;
  volatile uint8_t err = E_NONE;
  volatile bool startReq = false;
  float u1 = 60;                                    // test duty % (step 1); step 2 uses half of it
  uint8_t style = 1;                                // 0 smooth, 1 balanced, 2 fast
  // results
  float K = 0, tau = 0, theta = 0, u0 = 0, kp = 0, ki = 0, minPwm = 0;
  // internals
  float buf[N];
  int n = 0;
  float t = 0, stillT = 0, kss1 = 0, u2 = 0;
  bool retried = false;

  bool running() const { return state >= SETTLE && state <= STEP2; }
  void begin() { state = SETTLE; err = E_NONE; n = 0; t = 0; stillT = 0; retried = false; }
  void fail(uint8_t e) { state = FAILED; err = e; }
  void abort() { if (running()) fail(E_ABORT); }

  static float meanRange(const float* b, int from, int cnt) {
    float s = 0;
    for (int i = 0; i < cnt; i++) s += b[from + i];
    return s / cnt;
  }
  // first time the response crosses `level` (linear interpolation), -1 if never
  static float crossTime(const float* b, int cnt, float level, float dt) {
    for (int k = 0; k < cnt; k++) {
      if (b[k] >= level) {
        float prev = k ? b[k - 1] : 0.0f;
        float frac = (b[k] > prev) ? (level - prev) / (b[k] - prev) : 1.0f;
        return (k + frac) * dt;
      }
    }
    return -1;
  }
  // true when the last 0.5 s average equals the 0.5 s before (within ~1 %)
  bool isSteady(float& mean) const {
    if (n < 50) return false;
    float m1 = meanRange(buf, n - 25, 25), m0 = meanRange(buf, n - 50, 25);
    mean = m1;
    return fabsf(m1 - m0) <= 0.01f * fabsf(m1) + 0.5f;
  }

  // call every control cycle; returns the raw duty % to apply (no min-PWM compensation)
  float update(float rpm, float dt) {
    t += dt;
    if (state == SETTLE) {                          // wait until the motor stands still
      if (fabsf(rpm) < 2.0f) stillT += dt; else stillT = 0;
      if (stillT >= 0.3f || t > 4.0f) { state = STEP1; n = 0; t = 0; return u1; }
      return 0;
    }
    if (state != STEP1 && state != STEP2) return 0;

    float uNow = (state == STEP1) ? u1 : u2;
    if (n < N) buf[n++] = rpm;
    float mean = 0;
    bool steady = isSteady(mean);
    if (!steady) {
      if (n < N) return uNow;                       // keep waiting
      float m1 = meanRange(buf, N - 25, 25), m0 = meanRange(buf, N - 50, 25);
      mean = m1;                                    // timeout: accept only if nearly settled
      if (fabsf(m1 - m0) > 0.05f * fabsf(m1) + 0.5f) { fail(E_NOSETTLE); return 0; }
    }

    if (state == STEP1) {
      kss1 = mean;
      if (kss1 < -3.0f) { fail(E_NEG); return 0; }
      if (kss1 < 3.0f)  { fail(E_NOMOVE); return 0; }
      float t28 = crossTime(buf, n, 0.283f * kss1, dt);
      float t63 = crossTime(buf, n, 0.632f * kss1, dt);
      if (t28 < 0 || t63 <= t28) { fail(E_FIT); return 0; }
      tau = 1.5f * (t63 - t28);                     // two-point (28.3 % / 63.2 %) FOPDT fit
      theta = t63 - tau;
      if (tau < 2 * dt) tau = 2 * dt;
      if (theta < dt) theta = dt;
      state = STEP2; n = 0; t = 0; u2 = 0.5f * u1;
      return u2;
    }

    // ---- STEP2 finished: deadband + gain, then compute PI ----
    float kss2 = mean;
    if (kss2 < 3.0f && !retried) {                  // stalled inside the deadband -> try a higher duty
      retried = true; u2 = 0.75f * u1; n = 0; t = 0;
      return u2;
    }
    float slope = (kss1 - kss2) / (u1 - u2);        // RPM per % duty
    if (kss2 < 3.0f || slope <= 0) { fail(E_DEADBAND); return 0; }   // test duty too close to the deadband
    u0 = u1 - kss1 / slope;
    u0 = fminf(fmaxf(u0, 0.0f), 60.0f);
    K = slope;
    minPwm = 0.9f * u0;                             // slightly below the real deadband
    float Ka = K * (100.0f - minPwm) / 100.0f;      // gain seen by the PID (after min-PWM mapping)
    static const float F[3] = {1.5f, 0.6f, 0.3f};   // closed-loop time = F * tau ...
    static const float G[3] = {3.0f, 2.0f, 1.5f};   // ... but never faster than G * delay
    int s = style > 2 ? 2 : style;
    float lam = fmaxf(F[s] * tau, G[s] * theta);
    kp = tau / (Ka * (lam + theta));                // IMC / lambda tuning for PI
    ki = kp / tau;
    state = DONE;
    return 0;
  }
};
// END_AUTOTUNE

struct Motor {
  // ---- tunable parameters ----
  float kp = 0.5f, ki = 2.0f, kd = 0.0f, kf = 0.0f;  // PID + feed-forward (% per RPM)
  float sp = 0;                                      // setpoint RPM
  float manualPwm = 0;                               // % for manual mode
  float outLimit = 100;                              // max |output| %
  float minPwm = 0;                                  // % needed to just start the motor (deadband)
  float filt = 0.3f;                                 // speed filter 0.01..1 (1 = no filter)
  float ppr = 7;                                     // encoder pulses per channel per MOTOR rev
  float gear = 51.1f;                                // gearbox ratio. Measured: 28619 counts / 20 turns = 1431 counts/rev = 7*4*51.1
  uint8_t mode = 0;                                  // 0 = off, 1 = PID speed, 2 = manual PWM, 3 = auto-tune running
  bool invMotor = false;                             // flip motor direction
  bool invEnc = false;                               // flip encoder direction
  // ---- wave test (setpoint generator) ----
  float wType = 1, wLo = 0, wHi = 100, wPer = 4;     // 1 square 2 sine 3 triangle 4 sawtooth 5 chirp 6 random 7 staircase
  bool waveOn = false; float waveT = 0, waveRand = 0; int waveBucket = -1;
  // ---- state ----
  float rpm = 0, out = 0, integ = 0, prevRpm = 0, err = 0;
  int32_t lastCount = 0;
  AutoTuner at;
};
Motor M[2];

struct Field { const char* name; float Motor::*p; float lo; float hi; bool save; };
const Field FIELDS[] = {
  {"kp",        &Motor::kp,        0,      10000, true},
  {"ki",        &Motor::ki,        0,      10000, true},
  {"kd",        &Motor::kd,        0,      10000, true},
  {"kf",        &Motor::kf,        0,      100,   true},
  {"sp",        &Motor::sp,       -20000,  20000, false},
  {"manualPwm", &Motor::manualPwm,-100,    100,   false},
  {"outLimit",  &Motor::outLimit,  0,      100,   true},
  {"minPwm",    &Motor::minPwm,    0,      80,    true},
  {"filt",      &Motor::filt,      0.01f,  1,     true},
  {"ppr",       &Motor::ppr,       0.1f,   10000, true},
  {"gear",      &Motor::gear,      0.1f,   10000, true},
  {"wType",     &Motor::wType,     1,      7,     false},
  {"wLo",       &Motor::wLo,      -20000,  20000, false},
  {"wHi",       &Motor::wHi,      -20000,  20000, false},
  {"wPer",      &Motor::wPer,      0.2f,   600,   false},
};
const int NFIELDS = sizeof(FIELDS) / sizeof(FIELDS[0]);

// ---- encoders (interrupt, x4 quadrature decoding) ----
volatile int32_t encCount[2] = {0, 0};
volatile uint8_t encPrev[2]  = {0, 0};
int32_t zeroOff[2] = {0, 0};
DRAM_ATTR static const int8_t QEM[16] = {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0};

void IRAM_ATTR encISR(void* arg) {
  int i = (int)(intptr_t)arg;
  uint32_t in = REG_READ(GPIO_IN_REG);                  // pins < 32
  uint8_t s = (((in >> PIN_ENC_A[i]) & 1) << 1) | ((in >> PIN_ENC_B[i]) & 1);
  encCount[i] += QEM[(encPrev[i] << 2) | s];
  encPrev[i] = s;
}

// ---- sample ring buffer (control task -> web) ----
struct Sample { uint32_t t; float rpm[2], sp[2], out[2]; };
const int RING = 128;
Sample ring[RING];
volatile uint32_t seqHead = 0;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

WebServer server(80);
volatile uint32_t lastClientMs = 0;
String ipStr = "";
const char* netMode = "AP";

// =====================================================================
//                        PWM / MOTOR OUTPUT
// =====================================================================
void pwmInit(int i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM[i], PWM_FREQ, PWM_BITS);
#else
  ledcSetup(i, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_PWM[i], i);
#endif
}
void pwmWrite(int i, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_PWM[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

void applyMotor(int i, float outPct, bool useMinPwm) {
  Motor& m = M[i];
  float a = fabsf(outPct);
  if (a < 0.05f) {                                   // stop (coast)
    digitalWrite(PIN_IN1[i], LOW);
    digitalWrite(PIN_IN2[i], LOW);
    pwmWrite(i, 0);
    return;
  }
  if (useMinPwm && m.minPwm > 0) a = m.minPwm + (100.0f - m.minPwm) * a / 100.0f;
  bool fwd = outPct > 0;
  if (m.invMotor) fwd = !fwd;
  digitalWrite(PIN_IN1[i], fwd ? HIGH : LOW);
  digitalWrite(PIN_IN2[i], fwd ? LOW : HIGH);
  float maxDuty = (float)((1 << PWM_BITS) - 1);
  pwmWrite(i, (uint32_t)(a * maxDuty / 100.0f + 0.5f));
}

// =====================================================================
//                          CONTROL TASK
// =====================================================================
// Setpoint generator for the wave tests (runs in the control task, so it is perfectly smooth)
float waveValue(int i, float dt) {           // takes the motor INDEX (Arduino auto-prototypes can't see struct types)
  Motor& m = M[i];
  m.waveT += dt;
  float lo = m.wLo, hi = m.wHi, per = m.wPer;
  float mid = 0.5f * (lo + hi), amp = 0.5f * (hi - lo);
  float ph = fmodf(m.waveT, per) / per;                // 0..1 inside one period
  const float TWO_PI_F = 6.2831853f;
  switch ((int)m.wType) {
    case 1: return ph < 0.5f ? hi : lo;                                              // square
    case 2: return mid - amp * cosf(TWO_PI_F * ph);                                  // sine (starts at low)
    case 3: return ph < 0.5f ? lo + (hi - lo) * 2 * ph : hi - (hi - lo) * 2 * (ph - 0.5f);  // triangle
    case 4: return lo + (hi - lo) * ph;                                              // sawtooth
    case 5: {                                                                        // chirp 0.2 -> 3 Hz over `per` seconds
      const float f0 = 0.2f, f1 = 3.0f;
      float t = fmodf(m.waveT, per);
      return mid - amp * cosf(TWO_PI_F * (f0 * t + 0.5f * (f1 - f0) * t * t / per));
    }
    case 6: {                                                                        // random level every `per` seconds
      int b = (int)(m.waveT / per);
      if (b != m.waveBucket) { m.waveBucket = b; m.waveRand = lo + (hi - lo) * ((float)random(0, 10001) / 10000.0f); }
      return m.waveRand;
    }
    case 7: {                                                                        // staircase up and down, 5 levels
      int idx = (int)(ph * 10); if (idx > 9) idx = 9;
      int level = idx < 5 ? idx : 9 - idx;
      return lo + (hi - lo) * level / 4.0f;
    }
  }
  return lo;
}

void controlTask(void*) {
  TickType_t last = xTaskGetTickCount();
  uint32_t lastUs = micros();
  for (;;) {
    vTaskDelayUntil(&last, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    if (dt <= 0) dt = CONTROL_PERIOD_MS * 1e-3f;

    // safety: web page gone -> stop
    if (WATCHDOG_MS > 0 && (millis() - lastClientMs) > WATCHDOG_MS) {
      M[0].mode = 0; M[1].mode = 0;
    }

    Sample s;
    s.t = millis();
    for (int i = 0; i < 2; i++) {
      Motor& m = M[i];

      // --- speed measurement ---
      int32_t c = encCount[i];
      int32_t dc = c - m.lastCount;
      m.lastCount = c;
      float cpr = m.ppr * 4.0f * m.gear;               // counts per output-shaft revolution
      float raw = ((float)dc / dt) / cpr * 60.0f;      // RPM
      if (m.invEnc) raw = -raw;
      m.rpm += m.filt * (raw - m.rpm);

      // --- auto-tune start / abort handling ---
      if (m.at.startReq) { m.at.startReq = false; m.at.begin(); m.mode = 3; m.integ = 0; }
      if (m.mode != 3 && m.at.running()) m.at.abort();   // STOP pressed, mode changed or watchdog
      if (m.mode != 1) m.waveOn = false;                 // waves only run in PID mode

      // --- controller ---
      float out = 0;
      bool useMin = true;
      float lim = m.outLimit;
      if (m.mode == 3) {                               // auto-tune: raw duty, no limits
        if (m.at.running()) { out = m.at.update(m.rpm, dt); useMin = false; }
        if (!m.at.running()) {                         // finished or failed -> motor off
          if (m.at.state == AutoTuner::DONE) {
            m.kp = m.at.kp; m.ki = m.at.ki; m.kd = 0; m.kf = 0; m.minPwm = m.at.minPwm;
          }
          m.mode = 0; out = 0; useMin = true;
        }
        m.integ = 0;
      } else if (m.mode == 1) {
        if (m.waveOn) m.sp = waveValue(i, dt);
        float err = m.sp - m.rpm;
        m.err = err;
        m.integ += m.ki * err * dt;
        m.integ = constrain(m.integ, -lim, lim);       // anti-windup
        float d = -m.kd * (m.rpm - m.prevRpm) / dt;    // derivative on measurement
        out = m.kf * m.sp + m.kp * err + m.integ + d;
        out = constrain(out, -lim, lim);
      } else if (m.mode == 2) {
        out = constrain(m.manualPwm, -lim, lim);
        m.integ = 0;
      } else {
        m.integ = 0;
      }
      m.prevRpm = m.rpm;
      m.out = out;
      applyMotor(i, out, useMin);

      s.rpm[i] = m.rpm;
      s.sp[i]  = (m.mode == 1) ? m.sp : 0;
      s.out[i] = out;
    }
    portENTER_CRITICAL(&mux);
    ring[seqHead % RING] = s;
    seqHead = seqHead + 1;
    portEXIT_CRITICAL(&mux);
  }
}

// =====================================================================
//                         SAVE / LOAD (flash)
// =====================================================================
void saveAll() {
  Preferences p;
  p.begin("pid", false);
  char key[24];
  for (int i = 0; i < 2; i++) {
    for (int f = 0; f < NFIELDS; f++) {
      if (!FIELDS[f].save) continue;
      snprintf(key, sizeof key, "m%d_%s", i, FIELDS[f].name);
      p.putFloat(key, M[i].*(FIELDS[f].p));
    }
    snprintf(key, sizeof key, "m%d_invM", i); p.putBool(key, M[i].invMotor);
    snprintf(key, sizeof key, "m%d_invE", i); p.putBool(key, M[i].invEnc);
  }
  p.end();
}

void loadAll() {
  Preferences p;
  if (!p.begin("pid", true)) return;                   // nothing saved yet
  char key[24];
  for (int i = 0; i < 2; i++) {
    for (int f = 0; f < NFIELDS; f++) {
      if (!FIELDS[f].save) continue;
      snprintf(key, sizeof key, "m%d_%s", i, FIELDS[f].name);
      M[i].*(FIELDS[f].p) = p.getFloat(key, M[i].*(FIELDS[f].p));
    }
    snprintf(key, sizeof key, "m%d_invM", i); M[i].invMotor = p.getBool(key, M[i].invMotor);
    snprintf(key, sizeof key, "m%d_invE", i); M[i].invEnc   = p.getBool(key, M[i].invEnc);
  }
  p.end();
}

// =====================================================================
//                            WEB HANDLERS
// =====================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-S3 Dual Motor PID</title>
<style>
:root{--bg:#10141a;--card:#1a212b;--fg:#e6edf3;--mut:#8b98a5;--acc:#4ea1ff;--ok:#3fb950;--bad:#f85149;--bd:#2b3644}
*{box-sizing:border-box}
body{margin:0;font:14px system-ui,Segoe UI,sans-serif;background:var(--bg);color:var(--fg)}
header,.bar{display:flex;flex-wrap:wrap;gap:8px;align-items:center;padding:8px 14px}
header{background:#0b0f14;border-bottom:1px solid var(--bd)}
.bar{border-bottom:1px solid var(--bd);color:var(--mut)}
.grow{flex:1}
.mut{color:var(--mut)}
.pill{padding:2px 10px;border-radius:99px;font-size:12px}
.pill.ok{background:#12301b;color:var(--ok)}.pill.bad{background:#3a1517;color:var(--bad)}
button{background:#263241;color:var(--fg);border:1px solid var(--bd);border-radius:6px;padding:6px 12px;cursor:pointer;font:inherit}
button:hover{background:#2f3d50}
button.on{background:var(--acc);border-color:var(--acc);color:#04101e;font-weight:600}
button.danger{background:#7a1c22;border-color:#a3262e;font-weight:700}
input,select{background:#0f141b;color:var(--fg);border:1px solid var(--bd);border-radius:6px;padding:5px 7px;font:inherit;width:100%}
input[type=range]{padding:0;accent-color:var(--acc)}
input[type=checkbox]{width:auto}
.bar input[type=number]{width:80px}.bar select{width:auto}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,460px),1fr));gap:12px;padding:12px}
.card{background:var(--card);border:1px solid var(--bd);border-radius:10px;padding:12px}
h2{margin:0 0 8px;font-size:17px;display:flex;align-items:center;gap:8px}
.dot{width:12px;height:12px;border-radius:50%}
.live{display:grid;grid-template-columns:repeat(5,1fr);gap:6px;margin-bottom:8px}
.live div{background:#0f141b;border-radius:8px;padding:6px 8px}
.live label{display:block;font-size:11px;color:var(--mut)}.live b{font-size:17px;font-variant-numeric:tabular-nums}
canvas{display:block;width:100%;background:#0f141b;border-radius:8px}
.big{height:230px}.small{height:90px;margin-top:6px}
.row{display:flex;gap:8px;align-items:center;margin:8px 0}
.row>label{width:78px;color:var(--mut);flex:none}
.modes button{flex:1}
.grid{display:grid;grid-template-columns:repeat(4,1fr);gap:8px}
.grid label,.grid2 label{display:block;font-size:11px;color:var(--mut);margin-bottom:2px}
.grid2{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:8px}
details{margin-top:10px;background:#0f141b;border-radius:8px;padding:8px 10px}
summary{cursor:pointer;color:var(--mut)}
.chk{display:flex;gap:6px;align-items:center;margin-top:8px}
#toast{position:fixed;bottom:16px;left:50%;transform:translateX(-50%);background:#263241;padding:8px 16px;border-radius:8px;display:none;border:1px solid var(--bd)}
.elw{position:relative;margin-top:6px}
.elw::after{content:'';position:absolute;left:50%;top:50%;width:2px;height:14px;margin-left:-1px;transform:translateY(-50%);background:#6b7c8f;pointer-events:none;border-radius:1px}
input.el{position:relative;z-index:1;touch-action:none;background:transparent;margin:0;height:22px;padding:0}
@media(max-width:520px){.live{grid-template-columns:repeat(3,1fr)}.grid{grid-template-columns:repeat(2,1fr)}}
</style></head><body>
<header>
  <b>ESP32-S3 Dual Motor PID</b>
  <span id="net" class="mut"></span>
  <span id="conn" class="pill bad">offline</span>
  <span class="grow"></span>
  <button class="danger" onclick="stopAll()">STOP ALL</button>
  <button onclick="act('/api/zero')">Zero encoders</button>
  <button onclick="act('/api/save')">Save to flash</button>
</header>
<div class="bar">
  Graph window
  <select id="winsel" onchange="winMs=this.value*1000"><option value="5">5 s</option><option value="10" selected>10 s</option><option value="20">20 s</option><option value="60">60 s</option></select>
  Slider max RPM <input id="smax" type="number" value="300" min="1" onchange="setSmax(this.value)">
  <button id="pbtn" onclick="togglePause()">Pause graph</button>
  <button onclick="clearHist()">Clear</button>
  <button onclick="csv()">Download CSV</button>
  <span class="grow"></span>
  <span>Motors auto-stop if this page is closed.</span>
</div>
<main id="main"></main>
<div id="toast"></div>
<script>
const $=id=>document.getElementById(id);
const C=['#4ea1ff','#3fb950'];
const PID=[['kp','Kp',0.01],['ki','Ki',0.01],['kd','Kd',0.001],['kf','Kf (feed-fwd)',0.01]];
const SET=[['filt','Speed filter 0.01-1',0.05],['outLimit','Output limit %',1],['minPwm','Min PWM % (deadband)',1],['ppr','Encoder PPR (per channel)',1],['gear','Gear ratio',1]];
const hist=[[],[]];
let since=0,paused=false,winMs=10000,busy=false,wasOnline=false;
const waveRun=[false,false],waveT0=[0,0];

function card(i){
  return `<section class="card">
  <h2><span class="dot" style="background:${C[i]}"></span>Motor ${i+1}</h2>
  <div class="live">
    <div><label>Setpoint</label><b id="lsp${i}">0</b></div>
    <div><label>RPM</label><b id="lrpm${i}">0</b></div>
    <div><label>Error</label><b id="lerr${i}">0</b></div>
    <div><label>Output %</label><b id="lout${i}">0</b></div>
    <div><label>Counts</label><b id="lcnt${i}">0</b></div>
  </div>
  <canvas id="cv${i}" class="big"></canvas>
  <canvas id="co${i}" class="small"></canvas>
  <div class="row modes">
    <button id="md${i}_0" onclick="setMode(${i},0)">Off</button>
    <button id="md${i}_1" onclick="setMode(${i},1)">PID speed</button>
    <button id="md${i}_2" onclick="setMode(${i},2)">Manual PWM</button>
  </div>
  <div class="row"><label>Setpoint</label>
    <input type="range" id="sps${i}" min="-300" max="300" step="1" value="0" oninput="spSlide(${i},this.value,false)" onchange="spSlide(${i},this.value,true)">
    <input type="number" id="sp${i}" step="1" value="0" style="width:90px" onchange="spNum(${i},this.value)"> <span class="mut">RPM</span></div>
  <div class="row"><label>Manual</label>
    <input type="range" id="manualPwm${i}" min="-100" max="100" step="1" value="0" oninput="mp(${i},this.value,false)" onchange="mp(${i},this.value,true)">
    <span id="mpv${i}" style="width:48px;text-align:right">0</span><span class="mut">%</span></div>
  <div class="grid">${PID.map(f=>`<div><label>${f[1]}</label><input type="number" id="${f[0]}${i}" step="${f[2]}" min="0" onchange="send(${i},'${f[0]}',this.value)"><div class="elw"><input type="range" class="el" id="el_${f[0]}${i}" min="-1000" max="1000" step="1" value="0"></div></div>`).join('')}</div>
  <div class="mut" style="font-size:11px;margin-top:4px">Elastic sliders: drag right = increase, left = decrease. Further and longer = faster. Release = springs back to 0 and the value stays.</div>
  <div class="row"><label>Auto-tune</label>
    <input type="number" id="atpwm${i}" value="60" min="30" max="100" step="5" style="width:70px" title="Test PWM %">
    <select id="atstyle${i}" style="width:auto"><option value="0">Smooth</option><option value="1" selected>Balanced</option><option value="2">Fast</option></select>
    <button id="atb${i}" onclick="atStart(${i})">Start</button></div>
  <div class="mut" id="atmsg${i}" style="font-size:12px">Spins the motor for up to ~20 s at the test PWM % (use 50-70). Keep it free to spin.</div>
  <details><summary>Wave test (automatic setpoint)</summary>
    <div class="grid2">
      <div><label>Wave</label><select id="wType${i}" onchange="send(${i},'wType',this.value)"><option value="1">Square</option><option value="2">Sine</option><option value="3">Triangle</option><option value="4">Sawtooth</option><option value="5">Chirp (sweep)</option><option value="6">Random steps</option><option value="7">Staircase</option></select></div>
      <div><label>Low RPM</label><input type="number" id="wLo${i}" value="0" onchange="send(${i},'wLo',this.value)"></div>
      <div><label>High RPM</label><input type="number" id="wHi${i}" value="100" onchange="send(${i},'wHi',this.value)"></div>
      <div><label>Period (s)</label><input type="number" id="wPer${i}" value="4" min="0.2" step="0.5" onchange="send(${i},'wPer',this.value)"></div>
    </div>
    <div class="row"><button id="sqb${i}" onclick="waveToggle(${i})">Start wave</button></div>
    <div class="mut" style="font-size:11px">Period = one full cycle. Chirp: sweep time (0.2 to 3 Hz). Random: time between levels. Staircase: one up-and-down run. Changes apply live.</div>
  </details>
  <details><summary>Motor / encoder settings</summary>
    <div class="grid2">${SET.map(f=>`<div><label>${f[1]}</label><input type="number" id="${f[0]}${i}" step="${f[2]}" onchange="send(${i},'${f[0]}',this.value)"></div>`).join('')}</div>
    <div class="chk"><input type="checkbox" id="invMotor${i}" onchange="send(${i},'invMotor',this.checked?1:0)"><label for="invMotor${i}">Invert motor direction</label></div>
    <div class="chk"><input type="checkbox" id="invEnc${i}" onchange="send(${i},'invEnc',this.checked?1:0)"><label for="invEnc${i}">Invert encoder direction</label></div>
    <div class="mut" style="margin-top:6px">Tip: in Manual mode a positive % should give a positive RPM. If not, tick "Invert encoder".</div>
  </details>
  </section>`;
}

function toast(t){const e=$('toast');e.textContent=t;e.style.display='block';clearTimeout(e._t);e._t=setTimeout(()=>e.style.display='none',1800);}
function send(i,k,v){fetch(`/set?m=${i}&k=${k}&v=${encodeURIComponent(v)}`,{cache:'no-store'}).catch(()=>{});}
const lastT={};
function thr(k,ms){const n=performance.now();if(!lastT[k]||n-lastT[k]>ms){lastT[k]=n;return true}return false}
function spSlide(i,v,fin){$('sp'+i).value=v;if(fin||thr('sp'+i,80))send(i,'sp',v);}
function spNum(i,v){$('sps'+i).value=v;send(i,'sp',v);}
function mp(i,v,fin){$('mpv'+i).textContent=v;if(fin||thr('mp'+i,80))send(i,'manualPwm',v);}
function setSp(i,v){$('sp'+i).value=v;$('sps'+i).value=v;send(i,'sp',v);}
function showMode(i,m){for(let k=0;k<3;k++)$(`md${i}_${k}`).classList.toggle('on',k===m);}
function setMode(i,m){if(m!==1)sqStop(i);send(i,'mode',m);showMode(i,m);}
function setSmax(v){v=Math.max(1,+v||300);for(let i=0;i<2;i++){$('sps'+i).min=-v;$('sps'+i).max=v;}}

function setWaveBtn(i,on){const b=$('sqb'+i);b.textContent=on?'Stop wave':'Start wave';b.classList.toggle('on',on);}
function sqStop(i){
  if(!waveRun[i])return Promise.resolve();
  waveRun[i]=false;setWaveBtn(i,false);
  return fetch(`/set?m=${i}&k=waveOn&v=0`,{cache:'no-store'}).catch(()=>{});
}
async function waveToggle(i){
  if(waveRun[i]){await sqStop(i);setSp(i,0);return;}
  for(const k of ['wType','wLo','wHi','wPer'])await fetch(`/set?m=${i}&k=${k}&v=${encodeURIComponent($(k+i).value)}`,{cache:'no-store'}).catch(()=>{});
  await fetch(`/set?m=${i}&k=waveOn&v=1`,{cache:'no-store'}).catch(()=>{});
  waveRun[i]=true;waveT0[i]=performance.now();setWaveBtn(i,true);showMode(i,1);
}
// Elastic slider: displacement = speed of change (quadratic), speed also grows the longer you hold; springs back to 0 on release
function elastic(i,k,step,prec){
  const sl=$(`el_${k}${i}`),inp=$(k+i);
  let down=false,ret=false,raf=0,last=0,hold=0,lastSign=0,lastSend=0,vel=0;
  const loop=ts=>{
    if(!last)last=ts;
    const dt=Math.min(0.05,(ts-last)/1000);last=ts;
    if(down){
      const x=sl.value/1000,ax=Math.abs(x),sg=Math.sign(x);
      if(sg!==lastSign){hold=0;lastSign=sg;}
      if(ax>0.15)hold+=dt;else if(ax<0.05)hold=0;
      const acc=1+0.7*Math.min(hold,3);
      const v=parseFloat(inp.value)||0;
      const nv=Math.max(0,v+sg*ax*ax*(step*30+0.8*Math.abs(v))*acc*dt);
      if(nv!==v){inp.value=nv.toFixed(prec);if(ts-lastSend>60){send(i,k,inp.value);lastSend=ts;}}
    }else if(ret){
      let x=sl.value/1000;
      vel+=(-180*x-18*vel)*dt;x+=vel*dt;sl.value=Math.round(x*1000);
      if(Math.abs(x)<0.005&&Math.abs(vel)<0.05){sl.value=0;ret=false;}
    }
    if(down||ret)raf=requestAnimationFrame(loop);else{raf=0;last=0;}
  };
  sl.addEventListener('pointerdown',()=>{down=true;ret=false;hold=0;lastSign=0;last=0;if(!raf)raf=requestAnimationFrame(loop);});
  const up=()=>{if(!down)return;down=false;send(i,k,inp.value);ret=true;vel=0;last=0;if(!raf)raf=requestAnimationFrame(loop);};
  window.addEventListener('pointerup',up);window.addEventListener('pointercancel',up);
}
const atTimer=[null,null];
const AT_PH=['','Settling...','Step 1/2: measuring response...','Step 2/2: measuring deadband...'];
const AT_ERR={1:'Failed: motor did not move. Check wiring, encoder, PPR/gear, or raise the test PWM.',2:'Failed: speed was negative. Tick "Invert encoder" and retry.',3:'Failed: speed never settled. Check the encoder or try a higher test PWM.',4:'Failed: could not fit the response. Retry.',5:'Cancelled.',6:'Failed: test PWM is too close to the motor deadband. Raise the test PWM (e.g. 60-80).'};
function atStart(i){
  if(atTimer[i]){send(i,'mode',0);return;}
  sqStop(i);
  fetch(`/api/autotune?m=${i}&pwm=${$('atpwm'+i).value}&style=${$('atstyle'+i).value}`,{cache:'no-store'})
   .then(r=>{if(!r.ok)throw 0;$('atb'+i).textContent='Cancel';$('atmsg'+i).textContent='Starting...';atTimer[i]=setInterval(()=>atPoll(i),400);})
   .catch(()=>{$('atmsg'+i).textContent='Could not start (already running?)';});
}
async function atPoll(i){
  try{
    const d=await (await fetch('/api/tune?m='+i,{cache:'no-store'})).json();
    if(d.st>=1&&d.st<=3){$('atmsg'+i).textContent=AT_PH[d.st];return;}
    clearInterval(atTimer[i]);atTimer[i]=null;$('atb'+i).textContent='Start';
    if(d.st===4){
      $('atmsg'+i).textContent=`Done. Plant: gain ${d.K.toFixed(2)} RPM/%, time constant ${(d.tau*1000).toFixed(0)} ms, delay ${(d.theta*1000).toFixed(0)} ms, deadband ${d.u0.toFixed(1)} %. Applied: Kp ${d.kp.toFixed(3)}, Ki ${d.ki.toFixed(3)}, Kd 0, Kf 0, Min PWM ${d.minPwm.toFixed(1)}. Verify with the square-wave test, then Save to flash.`;
    }else $('atmsg'+i).textContent=AT_ERR[d.err]||'Auto-tune stopped.';
    loadParams();
  }catch(e){}
}
function stopAll(){sqStop(0);sqStop(1);fetch('/api/stop',{cache:'no-store'}).then(()=>{showMode(0,0);showMode(1,0);toast('Stopped');}).catch(()=>{});}
function act(u){fetch(u,{cache:'no-store'}).then(r=>r.text()).then(toast).catch(()=>toast('Failed'));}
function togglePause(){paused=!paused;$('pbtn').textContent=paused?'Resume graph':'Pause graph';$('pbtn').classList.toggle('on',paused);}
function clearHist(){hist[0].length=0;hist[1].length=0;}
function csv(){
  let s='t_ms,rpm1,sp1,out1,rpm2,sp2,out2\n';const n=Math.min(hist[0].length,hist[1].length);
  for(let k=0;k<n;k++){const a=hist[0][k],b=hist[1][k];s+=`${a.t},${a.rpm},${a.sp},${a.out},${b.rpm},${b.sp},${b.out}\n`;}
  const u=URL.createObjectURL(new Blob([s],{type:'text/csv'}));const l=document.createElement('a');l.href=u;l.download='pid_log.csv';l.click();URL.revokeObjectURL(u);
}

function fill(p){
  $('net').textContent=(p.net==='STA'?'WiFi':'Hotspot')+'  '+p.ip;
  p.m.forEach((m,i)=>{
    for(const k in m){const el=$(k+i);if(!el||el===document.activeElement)continue;if(el.type==='checkbox')el.checked=!!m[k];else el.value=m[k];}
    $('sps'+i).value=$('sp'+i).value;$('mpv'+i).textContent=$('manualPwm'+i).value;showMode(i,m.mode);
    if(m.waveOn&&!waveRun[i]){waveRun[i]=true;waveT0[i]=performance.now();setWaveBtn(i,true);}
  });
}
function loadParams(){fetch('/api/params',{cache:'no-store'}).then(r=>r.json()).then(fill).catch(()=>{});}
function online(o){const c=$('conn');c.textContent=o?'connected':'offline';c.className='pill '+(o?'ok':'bad');if(o&&!wasOnline)loadParams();wasOnline=o;}

async function poll(){
  if(busy)return;busy=true;
  try{
    const r=await fetch('/api/data?since='+since,{cache:'no-store'});
    const d=await r.json();since=d.seq;online(true);
    for(const s of d.s){for(let i=0;i<2;i++)hist[i].push({t:s[0],rpm:s[1+3*i],sp:s[2+3*i],out:s[3+3*i]});}
    for(let i=0;i<2;i++){
      if(hist[i].length>6500)hist[i].splice(0,hist[i].length-6000);
      const a=hist[i],p=a[a.length-1];
      if(p){$('lsp'+i).textContent=p.sp.toFixed(1);$('lrpm'+i).textContent=p.rpm.toFixed(1);$('lerr'+i).textContent=(p.sp-p.rpm).toFixed(1);$('lout'+i).textContent=p.out.toFixed(1);}
      $('lcnt'+i).textContent=d.cnt[i];
      if(document.activeElement.tagName!=='BUTTON')showMode(i,d.md[i]);
      if(waveRun[i]&&d.md[i]!==1&&performance.now()-waveT0[i]>1500)sqStop(i);
    }
  }catch(e){online(false);}
  busy=false;
}

function niceStep(r){const e=Math.pow(10,Math.floor(Math.log10(r)));const f=r/e;return(f<1.5?1:f<3?2:f<7?5:10)*e;}
function draw(cv,arr,series,tNow,fixed){
  const dpr=window.devicePixelRatio||1,w=cv.clientWidth,h=cv.clientHeight;if(!w||!h)return;
  if(cv.width!==Math.round(w*dpr)){cv.width=Math.round(w*dpr);cv.height=Math.round(h*dpr);}
  const g=cv.getContext('2d');g.setTransform(dpr,0,0,dpr,0,0);g.clearRect(0,0,w,h);
  const L=48,R=8,T=8,B=18,pw=w-L-R,ph=h-T-B,t0=tNow-winMs;
  let k0=arr.length;while(k0>0&&arr[k0-1].t>=t0-100)k0--;
  let lo,hi;
  if(fixed){lo=fixed[0];hi=fixed[1];}
  else{
    lo=Infinity;hi=-Infinity;
    for(let k=k0;k<arr.length;k++)for(const s of series){const v=arr[k][s.key];if(v<lo)lo=v;if(v>hi)hi=v;}
    if(!isFinite(lo)){lo=0;hi=10;}
    lo=Math.min(lo,0);hi=Math.max(hi,0);
    const pad=Math.max((hi-lo)*0.08,2);hi+=pad;if(lo<0)lo-=pad;
  }
  const Y=v=>T+ph*(1-(v-lo)/(hi-lo)),X=t=>L+pw*(1-(tNow-t)/winMs);
  g.font='11px system-ui';g.lineWidth=1;
  const st=niceStep((hi-lo)/4);
  g.fillStyle='#8b98a5';g.textAlign='right';g.textBaseline='middle';
  for(let v=Math.ceil(lo/st)*st;v<=hi+1e-9;v+=st){const y=Y(v);g.strokeStyle=Math.abs(v)<1e-9?'#516173':'#222c38';g.beginPath();g.moveTo(L,y);g.lineTo(L+pw,y);g.stroke();g.fillText(String(+v.toFixed(2)),L-5,y);}
  g.textAlign='center';g.textBaseline='top';
  for(let k=0;k<=5;k++){const x=L+pw*k/5;g.strokeStyle='#222c38';g.beginPath();g.moveTo(x,T);g.lineTo(x,T+ph);g.stroke();g.fillText((-(winMs/1000)*(1-k/5)).toFixed(0)+'s',x,T+ph+4);}
  g.save();g.beginPath();g.rect(L,T,pw,ph);g.clip();
  for(const s of series){
    g.strokeStyle=s.color;g.lineWidth=1.6;g.beginPath();
    for(let k=k0;k<arr.length;k++){const p=arr[k],x=X(p.t),y=Y(p[s.key]);if(k===k0)g.moveTo(x,y);else g.lineTo(x,y);}
    g.stroke();
  }
  g.restore();
  g.textAlign='left';g.textBaseline='top';let lx=L+8;
  for(const s of series){g.fillStyle=s.color;g.fillRect(lx,T+5,10,3);g.fillStyle='#c9d4df';g.fillText(s.name,lx+14,T+1);lx+=g.measureText(s.name).width+30;}
}
function render(){
  if(paused)return;
  for(let i=0;i<2;i++){
    const a=hist[i];if(!a.length)continue;const tn=a[a.length-1].t;
    draw($('cv'+i),a,[{key:'sp',color:'#f0b429',name:'Setpoint'},{key:'rpm',color:C[i],name:'RPM'}],tn);
    draw($('co'+i),a,[{key:'out',color:'#b48cff',name:'Output %'}],tn,[-100,100]);
  }
}
$('main').innerHTML=card(0)+card(1);
for(let i=0;i<2;i++)PID.forEach(f=>elastic(i,f[0],f[2],f[0]==='kd'?4:3));
loadParams();setInterval(poll,100);setInterval(render,50);
</script></body></html>)rawliteral";

inline void touch() { lastClientMs = millis(); }

void handleRoot() {
  touch();
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html", INDEX_HTML);
}

// /api/data?since=N  -> batch of new samples (full 50 Hz resolution)
void handleData() {
  touch();
  static Sample copy[RING];
  static char buf[12288];
  int n = 0;
#define APPEND(...) do { if (n < (int)sizeof(buf) - 1) { n += snprintf(buf + n, sizeof(buf) - n, __VA_ARGS__); if (n > (int)sizeof(buf) - 1) n = sizeof(buf) - 1; } } while (0)

  uint32_t since = server.hasArg("since") ? strtoul(server.arg("since").c_str(), NULL, 10) : 0;
  uint32_t head, start, cnt;
  portENTER_CRITICAL(&mux);
  head = seqHead;
  start = since;
  if (start > head) start = head;
  if (head - start > (uint32_t)RING) start = head - RING;
  cnt = head - start;
  for (uint32_t k = 0; k < cnt; k++) copy[k] = ring[(start + k) % RING];
  portEXIT_CRITICAL(&mux);

  int32_t c0 = encCount[0] - zeroOff[0]; if (M[0].invEnc) c0 = -c0;
  int32_t c1 = encCount[1] - zeroOff[1]; if (M[1].invEnc) c1 = -c1;
  APPEND("{\"seq\":%lu,\"md\":[%d,%d],\"cnt\":[%ld,%ld],\"s\":[",
         (unsigned long)head, M[0].mode, M[1].mode, (long)c0, (long)c1);
  for (uint32_t k = 0; k < cnt; k++) {
    const Sample& s = copy[k];
    APPEND("%s[%lu,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f]", k ? "," : "", (unsigned long)s.t,
           s.rpm[0], s.sp[0], s.out[0], s.rpm[1], s.sp[1], s.out[1]);
  }
  APPEND("]}");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
#undef APPEND
}

void handleParams() {
  touch();
  static char buf[3072];
  int n = 0;
#define APPEND(...) do { if (n < (int)sizeof(buf) - 1) { n += snprintf(buf + n, sizeof(buf) - n, __VA_ARGS__); if (n > (int)sizeof(buf) - 1) n = sizeof(buf) - 1; } } while (0)
  APPEND("{\"ip\":\"%s\",\"net\":\"%s\",\"m\":[", ipStr.c_str(), netMode);
  for (int i = 0; i < 2; i++) {
    APPEND("%s{", i ? "," : "");
    for (int f = 0; f < NFIELDS; f++) APPEND("\"%s\":%.5g,", FIELDS[f].name, (double)(M[i].*(FIELDS[f].p)));
    APPEND("\"mode\":%d,\"invMotor\":%d,\"invEnc\":%d,\"waveOn\":%d}", M[i].mode, M[i].invMotor ? 1 : 0, M[i].invEnc ? 1 : 0, M[i].waveOn ? 1 : 0);
  }
  APPEND("]}");
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
#undef APPEND
}

bool setParam(int i, const String& k, float v) {
  Motor& m = M[i];
  if (k == "mode") {
    uint8_t nm = (uint8_t)constrain((int)v, 0, 2);
    if (nm != m.mode) { m.integ = 0; m.prevRpm = m.rpm; m.mode = nm; }
    return true;
  }
  if (k == "invMotor") { m.invMotor = v > 0.5f; return true; }
  if (k == "invEnc")   { m.invEnc = v > 0.5f; return true; }
  if (k == "waveOn") {
    if (v > 0.5f) {
      if (m.mode == 3) return false;                   // not during auto-tune
      if (m.mode != 1) { m.integ = 0; m.prevRpm = m.rpm; m.mode = 1; }
      m.waveT = 0; m.waveBucket = -1; m.waveOn = true;
    } else m.waveOn = false;
    return true;
  }
  for (int f = 0; f < NFIELDS; f++) {
    if (k == FIELDS[f].name) {
      m.*(FIELDS[f].p) = constrain(v, FIELDS[f].lo, FIELDS[f].hi);
      return true;
    }
  }
  return false;
}

void handleSet() {
  touch();
  if (!server.hasArg("m") || !server.hasArg("k") || !server.hasArg("v")) { server.send(400, "text/plain", "missing args"); return; }
  int i = server.arg("m").toInt();
  if (i < 0 || i > 1) { server.send(400, "text/plain", "bad motor"); return; }
  float v = server.arg("v").toFloat();
  if (v != v || fabsf(v) > 1e9f) { server.send(400, "text/plain", "bad value"); return; }
  bool ok = setParam(i, server.arg("k"), v);
  server.send(ok ? 200 : 400, "text/plain", ok ? "ok" : "unknown param");
}

void handleStop() {
  touch();
  M[0].mode = 0; M[1].mode = 0;
  server.send(200, "text/plain", "Stopped");
}
void handleSave() {
  touch();
  saveAll();
  server.send(200, "text/plain", "Saved to flash");
}
void handleZero() {
  touch();
  zeroOff[0] = encCount[0];
  zeroOff[1] = encCount[1];
  server.send(200, "text/plain", "Encoders zeroed");
}

void handleAutotune() {
  touch();
  int i = server.arg("m").toInt();
  if (i < 0 || i > 1) { server.send(400, "text/plain", "bad motor"); return; }
  Motor& m = M[i];
  if (m.mode == 3 || m.at.startReq || m.at.running()) { server.send(409, "text/plain", "already running"); return; }
  m.at.u1 = constrain(server.arg("pwm").toFloat(), 30.0f, 100.0f);
  m.at.style = (uint8_t)constrain(server.arg("style").toInt(), 0, 2);
  m.at.startReq = true;                                // control task starts it
  server.send(200, "text/plain", "started");
}

void handleTune() {
  touch();
  int i = server.arg("m").toInt();
  if (i < 0 || i > 1) { server.send(400, "text/plain", "bad motor"); return; }
  Motor& m = M[i];
  char buf[256];
  snprintf(buf, sizeof buf,
           "{\"st\":%d,\"err\":%d,\"K\":%.4g,\"tau\":%.4g,\"theta\":%.4g,\"u0\":%.4g,\"kp\":%.4g,\"ki\":%.4g,\"minPwm\":%.4g}",
           m.at.startReq ? 1 : (int)m.at.state, (int)m.at.err, m.at.K, m.at.tau, m.at.theta, m.at.u0, m.at.kp, m.at.ki, m.at.minPwm);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", buf);
}

// =====================================================================
//                               WIFI
// =====================================================================
void startWiFi() {
  WiFi.setHostname(HOSTNAME);
  bool sta = false;
  if (strlen(STA_SSID) > 0 && strcmp(STA_SSID, "YOUR_WIFI") != 0) {
    Serial.printf("Connecting to WiFi '%s' ", STA_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(STA_SSID, STA_PASS);
    uint32_t t0 = millis();
    bool blink = false;
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < STA_TIMEOUT_MS) {
      blink = !blink;
      led(blink, false, false);                        // red blink
      delay(250); Serial.print('.');
    }
    led(false, false, false);
    Serial.println();
    sta = (WiFi.status() == WL_CONNECTED);
  }
  if (sta) {
    netMode = "STA";
    ipStr = WiFi.localIP().toString();
    WiFi.setAutoReconnect(true);
    led(false, true, false);                           // green for 20 s (handled in ledService())
    ledGreenUntil = millis() + LED_GREEN_MS;
    staWasConnected = true;
  } else {
    Serial.println("Home WiFi not available -> starting hotspot");
    led(false, false, true);                           // blue (then blinking, see ledService())
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    netMode = "AP";
    ipStr = WiFi.softAPIP().toString();
  }
  WiFi.setSleep(false);                                // lower latency
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
  Serial.printf("\n=== Open  http://%s   (or http://%s.local) ===\n", ipStr.c_str(), HOSTNAME);
  if (!sta) Serial.printf("Hotspot: '%s'  password: '%s'\n", AP_SSID, AP_PASS);
}

// =====================================================================
//                           SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);                        // TB6612 enabled
  for (int i = 0; i < 2; i++) {
    pinMode(PIN_IN1[i], OUTPUT); digitalWrite(PIN_IN1[i], LOW);
    pinMode(PIN_IN2[i], OUTPUT); digitalWrite(PIN_IN2[i], LOW);
    pwmInit(i); pwmWrite(i, 0);
    pinMode(PIN_ENC_A[i], INPUT_PULLUP);
    pinMode(PIN_ENC_B[i], INPUT_PULLUP);
    encPrev[i] = (digitalRead(PIN_ENC_A[i]) << 1) | digitalRead(PIN_ENC_B[i]);
    attachInterruptArg(PIN_ENC_A[i], encISR, (void*)(intptr_t)i, CHANGE);
    attachInterruptArg(PIN_ENC_B[i], encISR, (void*)(intptr_t)i, CHANGE);
  }
  loadAll();
  lastClientMs = millis();

  startWiFi();

  server.on("/", handleRoot);
  server.on("/api/data", handleData);
  server.on("/api/params", handleParams);
  server.on("/set", handleSet);
  server.on("/api/stop", handleStop);
  server.on("/api/save", handleSave);
  server.on("/api/zero", handleZero);
  server.on("/api/autotune", handleAutotune);
  server.on("/api/tune", handleTune);
  server.onNotFound([]() { server.send(404, "text/plain", "not found"); });
  server.begin();

  xTaskCreatePinnedToCore(controlTask, "pid", 4096, NULL, 5, NULL, 1);
}

// Non-blocking status LED, called from loop()
void ledService() {
  uint32_t now = millis();
  bool isAP = (netMode[0] == 'A');
  if (isAP) {
    static int lastSta = 0;
    int c = WiFi.softAPgetStationNum();
    if (c > lastSta) ledGreenUntil = now + LED_GREEN_MS;        // someone joined the hotspot
    lastSta = c;
  } else {
    bool conn = (WiFi.status() == WL_CONNECTED);
    if (conn && !staWasConnected) ledGreenUntil = now + LED_GREEN_MS;   // (re)connected
    staWasConnected = conn;
  }
  if (ledGreenUntil) {
    if ((int32_t)(now - ledGreenUntil) >= 0) ledGreenUntil = 0;
    else { led(false, true, false); return; }                   // green phase
  }
  bool on = ((now / 500) % 2) == 0;
  if (isAP) led(false, false, on);                              // blue blinking = hotspot open
  else if (!staWasConnected) led(on, false, false);             // red blinking = WiFi lost
  else led(false, false, false);
}

void loop() {
  ledService();
  server.handleClient();
  delay(1);
}