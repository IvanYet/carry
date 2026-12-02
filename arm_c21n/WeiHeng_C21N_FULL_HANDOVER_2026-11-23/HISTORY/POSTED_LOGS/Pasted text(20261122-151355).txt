/*
 * arm_firmware.ino — ESP32-S3 Arm Board
 * 5 x NEMA17 on TB6600 (step/dir), 5 x AS5600 behind a TCA9548A, 5 homing switches, MG996R gripper.
 *
 * Arduino IDE:  Board "ESP32S3 Dev Module", Tools > USB CDC On Boot: Enabled
 *               (the PC link uses the native USB port, /dev/ttyACM0 in Linux; this keeps GPIO44 = UART0 RX
 *               free for the gripper servo)
 * Libraries:    none beyond the ESP32 core (the servo uses the chip's LEDC PWM directly)
 *
 * Core 1 (loop) does nothing but generate step pulses. Core 0 runs serial, encoders, homing and the gripper.
 *
 * ---------------- Serial protocol (text lines ending in '\n') ----------------
 * Joint order everywhere: base_joint joint_1 joint_2 joint_3 joint_4 gripper
 * Angles are the URDF/model angles in radians; the gripper is left_finger_joint in metres.
 *
 *   PC -> ESP32
 *     H                     home all joints (order in HOMING_ORDER)
 *     H <i>                 home one joint, i = 0..4            (bring-up)
 *     P q0 q1 q2 q3 q4 g    target positions (ROS sends this)
 *     A <i> <q>             move one homed joint to q radians    (bring-up)
 *     X                     stop all motion; also aborts homing
 *     R                     clear a fault (joints must be homed again)
 *     M 0 | M 1             motors off / on (off loses the homing)
 *     G <us>                drive the gripper servo directly     (calibration)
 *     V <scale>             speed scale 0.05..1.0 for A and P moves (default 1.0; use ~0.3 for first tests)
 *     Q                     toggle the J lines (quieter serial monitor; not saved, back on after reset)
 *     ?                     print configuration, status and the last fault
 *
 *   ESP32 -> PC
 *     J <state> q0 q1 q2 q3 q4 g   50 Hz; state 0 = not homed, 1 = homing, 2 = ready, 3 = fault
 *     I <text>                     information
 *     F <text>                     fault or error
 */

#include <Arduino.h>
#include <Wire.h>
#include <stdarg.h>
#include <functional>
#include "driver/gpio.h"

// ======================= Board (all verified on the real arm) =======================
static const int I2C_SDA_PIN = 39;            // SDA = 39
static const int I2C_SCL_PIN = 38;            // SCL = 38
static const uint32_t I2C_CLOCK = 50000;
static const int SERVO_PIN = 44;
static const int LED_PIN = 21;
static const uint8_t AS5600_ADDR = 0x36;
static const int ENA_ENABLE_LEVEL = LOW;      // TB6600 enabled with ENA low
static const int SW_PRESSED_LEVEL = HIGH;     // homing switches read HIGH when pressed

// ======================= Mechanics =======================
// Microstepping per axis. MUST match the DIP switches on each TB6600 (order: base, joint_1..joint_4).
static const float MICROSTEPS[5] = {8.0f, 16.0f, 16.0f, 8.0f, 8.0f};
// Release a joint's driver (ENA off, motor free, no heat) after it has been standing still this long (ms).
// 0 = hold forever. Order: base, joint_1..joint_4. The driver turns back on when a move is commanded.
static const uint32_t IDLE_OFF_MS[5] = {0, 0, 0, 0, 1500};
static const float ENC_COUNTS_PER_REV  = 4096.0f;
static const float TRACK_TOL_MOTOR_RAD = 0.8f;   // encoder vs step-count disagreement (at the motor) that trips a fault
static const uint32_t DEBOUNCE_US  = 3000;
static const uint32_t PULSE_US     = 25;   // STEP high and long on purpose: short pulses were missed by
                                           // joint_2's driver, whose PUL line (GPIO17) only reaches ~2.3 V
static const uint32_t DIR_SETUP_US = 20;

struct AxisCfg {
  const char* name;
  uint8_t ena, dir, pul, sw;   // pins
  float ratio;                 // motor turns per joint turn
  uint8_t muxCh;               // TCA9548A channel of this joint's AS5600
  int8_t dirSign;              // DIR_SIGN from homing_calibration: +1 means DIR HIGH moves away from the switch
  int8_t encSign;              // ENC_SIGN from homing_calibration
  float qSwitch;               // model angle (rad) where the switch triggers
  int8_t m;                    // +1: model angle grows moving away from the switch, -1: it shrinks
  float qLower, qUpper;        // URDF limits (rad); commands are clamped to these
  float vMax, aMax;            // firmware ceiling: joint rad/s and rad/s^2
  float homeFast, homeSlow;    // homing speeds, rad/s
  float backoff;               // individual rest distance after homing (rad)
};

static const int NAX = 5;
static const AxisCfg cfg[NAX] = {
  // name          ENA DIR PUL  SW  ratio  mux dir enc  qSwitch   m   qLower  qUpper  vMax  aMax  fast   slow   backoff
  {"base_joint",   14, 13, 12, 40,  3.75f, 0,  +1, +1,   0.00f, +1,   0.02f,  2.65f, 1.0f, 2.0f, 0.50f, 0.10f, 0.05f},
  {"joint_1",      11, 10,  9, 41, 40.0f,  1,  -1, +1,   0.40f, -1,  -1.60f,  0.30f, 0.6f, 1.0f, 0.25f, 0.06f, 0.10f},   // ~3 deg (0.05 rad) backlash: qUpper + backlash stays 1 deg short of the switch
  {"joint_2",       8, 18, 17, 42, 40.0f,  2,  -1, -1,  -1.25f, +1,  -1.23f,  1.60f, 0.6f, 1.0f, 0.25f, 0.06f, 0.05f},
  {"joint_3",      16, 15,  7,  2, 20.0f,  3,  1, +1,   1.31f, -1,  -1.54f,  1.26f, 1.0f, 2.0f, 0.40f, 0.10f, 0.05f},   // qUpper = qSwitch - backoff, so moves never press the switch
  {"joint_4",       6,  5,  4,  1, 20.0f,  4,  1, +1,  -1.57f, +1,  -1.55f,  3.14f, 1.0f, 2.0f, 0.40f, 0.10f, 0.05f},
};
// Base first, wrist last: base_joint, joint_1, joint_2, joint_3, joint_4.
static const int HOMING_ORDER[NAX] = {1, 3, 4, 2, 0};

// ======================= Gripper =======================
static const float GRIP_MAX_M      = 0.04f;   // left_finger_joint upper limit in the URDF
static const int   SERVO_US_AT_0   = 2200;    // calibrated with "G <us>": fingers fully closed (position 0)
static const int   SERVO_US_AT_MAX = 800;     // calibrated: fingers fully open (position 0.04 m)
static const float GRIP_SPEED      = 0.05f;   // m/s

// ======================= Shared state (core 0 <-> core 1) =======================
enum : uint8_t { MODE_POS = 0, MODE_SEEK = 1 };

struct AxisRT {
  volatile int32_t pos = 0;          // steps, positive = away from the switch (written by core 1)
  volatile int32_t target = 0;       // steps (written by core 0)
  volatile float vmax = 100.0f;      // steps/s
  volatile float amax = 1000.0f;     // steps/s^2
  volatile uint8_t mode = MODE_POS;
  volatile bool guard = false;       // fault if the switch gets pressed while moving toward it
  volatile bool triggered = false;   // set by core 1 when a seek hits the switch
  volatile int32_t trigPos = 0;
  volatile bool swPressed = false;   // debounced switch state
  volatile float velPub = 0;         // copy of vel for core 0
  // core 1 only
  float vel = 0, phase = 0;
  bool rawPrev = false;
  uint32_t rawSince = 0;
  int32_t posAtEdge = 0;
  int dirLevel = -1;
  uint32_t dirT = 0;
  bool pulHigh = false;
  uint32_t pulT = 0;
};
static AxisRT rt[NAX];

static volatile bool g_fault = false;
static volatile int  g_faultAxis = -1;      // set by core 1 when a switch is hit unexpectedly
static volatile bool g_motorsOn = true;

// ======================= Core 0 state =======================
static bool g_homingActive = false;
static bool g_abort = false;
static bool axisHomed[NAX] = {false, false, false, false, false};
static char g_faultMsg[120] = "";
static bool g_faultReported = false;

static int32_t posZero[NAX];
static float   encZero[NAX];
static int32_t encCounts[NAX];
static int32_t encPosAt[NAX];     // step position sampled together with encCounts
static int     encLastRaw[NAX];
static int     encFails[NAX];
static bool    encValid[NAX];
static uint8_t muxAddr = 0;
static bool     axEnabled[5] = {true, true, true, true, true};   // driver ENA state (false = motor released)
static uint32_t idleSince[5] = {0, 0, 0, 0, 0};

static const uint32_t SERVO_FREQ_HZ  = 50;
static const uint8_t  SERVO_RES_BITS = 14;
static const uint8_t  SERVO_LEDC_CH  = 0;    // only used by ESP32 Arduino core 2.x
static bool  servoAttached = false;
static bool  gripActive = false;
static float gripTarget = 0.0f, gripPos = 0.0f;
static int   lastServoUs = -1;

static uint32_t tEnc = 0, tState = 0, tWarn = 0;
static bool g_quiet = false;
static float g_speedScale = 1.0f;

static inline float motorStepsPerRev(int i) { return 200.0f * MICROSTEPS[i]; }   // 1.8 deg motors
static inline float countsPerStep(int i) { return ENC_COUNTS_PER_REV / motorStepsPerRev(i); }
static inline float spr(int i) { return motorStepsPerRev(i) * cfg[i].ratio / TWO_PI; }  // steps per joint radian

// =====================================================================================
//                                    CORE 1: steps
// =====================================================================================
static inline bool tryStep(int i, int d, uint32_t now) {
  AxisRT& r = rt[i];
  const AxisCfg& c = cfg[i];
  if (r.pulHigh || (uint32_t)(now - r.pulT) < PULSE_US) return false;
  int level = ((d > 0) == (c.dirSign > 0)) ? HIGH : LOW;
  if (level != r.dirLevel) {
    digitalWrite(c.dir, level);
    r.dirLevel = level;
    r.dirT = now;
    return false;
  }
  if ((uint32_t)(now - r.dirT) < DIR_SETUP_US) return false;
  digitalWrite(c.pul, HIGH);
  r.pulHigh = true;
  r.pulT = now;
  r.pos = r.pos + d;
  return true;
}

static inline void stopNow(AxisRT& r) {
  r.vel = 0;
  r.phase = 0;
  r.velPub = 0;
}

static inline void runAxis(int i, uint32_t now, float dt) {
  AxisRT& r = rt[i];
  const AxisCfg& c = cfg[i];

  bool raw = (digitalRead(c.sw) == SW_PRESSED_LEVEL);
  if (raw && !r.rawPrev) { r.rawSince = now; r.posAtEdge = r.pos; }
  r.rawPrev = raw;
  bool pressed = raw && (uint32_t)(now - r.rawSince) >= DEBOUNCE_US;
  r.swPressed = pressed;

  if (r.pulHigh && (uint32_t)(now - r.pulT) >= PULSE_US) {
    digitalWrite(c.pul, LOW);
    r.pulHigh = false;
    r.pulT = now;
  }

  if (g_fault || !g_motorsOn) { stopNow(r); return; }

  if (pressed) {
    if (r.mode == MODE_SEEK) {
      r.trigPos = r.posAtEdge;
      r.target = r.pos;
      r.mode = MODE_POS;
      stopNow(r);
      r.triggered = true;
      return;
    }
    if (r.guard && r.vel < 0) {
      g_faultAxis = i;
      g_fault = true;
      stopNow(r);
      return;
    }
  }

  int32_t err = r.target - r.pos;
  float amax = r.amax, vmax = r.vmax;
  if (err == 0 && fabsf(r.vel) <= sqrtf(2.0f * amax)) { stopNow(r); return; }

  float vdes = 0.0f;
  if (err != 0) {
    vdes = sqrtf(2.0f * amax * (float)abs((int)err));
    if (vdes > vmax) vdes = vmax;
    if (err < 0) vdes = -vdes;
  }
  float dv = amax * dt;
  if (r.vel < vdes) { r.vel += dv; if (r.vel > vdes) r.vel = vdes; }
  else              { r.vel -= dv; if (r.vel < vdes) r.vel = vdes; }
  r.velPub = r.vel;

  r.phase += r.vel * dt;
  if (r.phase >= 1.0f)       { if (tryStep(i, +1, now)) r.phase -= 1.0f; }
  else if (r.phase <= -1.0f) { if (tryStep(i, -1, now)) r.phase += 1.0f; }
  if (r.phase > 2.0f) r.phase = 2.0f; else if (r.phase < -2.0f) r.phase = -2.0f;
}

void loop() {
  static uint32_t last = micros();
  uint32_t now = micros();
  float dt = (float)(uint32_t)(now - last) * 1e-6f;
  last = now;
  if (dt > 0.001f) dt = 0.001f;
  for (int i = 0; i < NAX; i++) runAxis(i, now, dt);
}

// =====================================================================================
//                                    CORE 0: everything else
// =====================================================================================
static void pump();

static void sendTagged(char tag, const char* fmt, va_list ap) {
  char buf[200];
  vsnprintf(buf, sizeof(buf), fmt, ap);
  Serial.printf("%c %s\n", tag, buf);
}
static void sendInfo(const char* fmt, ...)  { va_list ap; va_start(ap, fmt); sendTagged('I', fmt, ap); va_end(ap); }
static void sendFault(const char* fmt, ...) { va_list ap; va_start(ap, fmt); sendTagged('F', fmt, ap); va_end(ap); }
static void raiseFault(const char* fmt, ...) {
  if (g_fault) return;
  va_list ap; va_start(ap, fmt);
  vsnprintf(g_faultMsg, sizeof(g_faultMsg), fmt, ap);
  va_end(ap);
  g_fault = true;
}

static bool allHomed() {
  for (int i = 0; i < NAX; i++) if (!axisHomed[i]) return false;
  return true;
}

// ---------------- encoders ----------------
static bool readRawAngle(int ch, int& out) {
  Wire.beginTransmission(muxAddr);
  Wire.write((uint8_t)(1 << ch));
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write((uint8_t)0x0C);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)AS5600_ADDR, 2) != 2) return false;
  int hi = Wire.read();
  int lo = Wire.read();
  out = ((hi << 8) | lo) & 0x0FFF;
  return true;
}

static void readEncoders() {
  if (!muxAddr) return;
  for (int i = 0; i < NAX; i++) {
    int raw;
    bool ok = readRawAngle(cfg[i].muxCh, raw);
    int32_t p = rt[i].pos;
    if (!ok) { if (encFails[i] < 1000) encFails[i]++; continue; }
    encFails[i] = 0;
    if (encLastRaw[i] < 0) {
      encCounts[i] = raw;
    } else {
      int d = raw - encLastRaw[i];
      if (d > 2048) d -= 4096; else if (d < -2048) d += 4096;
      encCounts[i] += d;
    }
    encLastRaw[i] = raw;
    encPosAt[i] = p;
    encValid[i] = true;
  }
}

static float cEnc(int i)   { return cfg[i].encSign * ((float)encCounts[i] - encZero[i]) / ENC_COUNTS_PER_REV * TWO_PI / cfg[i].ratio; }
static float cStepsAtEnc(int i) { return (float)(encPosAt[i] - posZero[i]) / spr(i); }
static float cStepsNow(int i)   { return (float)(rt[i].pos - posZero[i]) / spr(i); }

static float g_trackTol = TRACK_TOL_MOTOR_RAD;

static void checkTracking() {
  if (g_fault) return;
  for (int i = 0; i < NAX; i++) {
    if (!axisHomed[i]) continue;
    if (encFails[i] > 25) {
      raiseFault("%s: encoder on mux channel %d stopped answering", cfg[i].name, cfg[i].muxCh);
      return;
    }
    if (!axEnabled[i]) continue;
    float errMotor = (cEnc(i) - cStepsAtEnc(i)) * cfg[i].ratio;
    if (g_trackTol > 0.0f && fabsf(errMotor) > g_trackTol) {
      raiseFault("%s: encoder and step count disagree by %.0f motor-deg (missed steps, stall or blocked joint)",
                 cfg[i].name, errMotor * RAD_TO_DEG);
      return;
    }
  }
}

static float reportedQ(int i) {
  const AxisCfg& c = cfg[i];
  if (!axisHomed[i]) return c.qSwitch + c.m * c.backoff;
  float cc = encValid[i] ? cEnc(i) : cStepsNow(i);
  return c.qSwitch + c.m * cc;
}

// ---------------- driver release / wake ----------------
static void driverOn(int i) {
  if (axEnabled[i]) return;
  if (axisHomed[i] && encValid[i]) {
    rt[i].pos = posZero[i] + (int32_t)lroundf(cEnc(i) * spr(i));
    rt[i].target = rt[i].pos;
  }
  digitalWrite(cfg[i].ena, ENA_ENABLE_LEVEL);
  axEnabled[i] = true;
  vTaskDelay(pdMS_TO_TICKS(15));
}

static void releaseIdleDrivers(uint32_t now) {
  bool blocked = g_fault || g_homingActive || !g_motorsOn;
  for (int i = 0; i < NAX; i++) {
    if (blocked || IDLE_OFF_MS[i] == 0 || !axEnabled[i] || !axisHomed[i] ||
        rt[i].mode != MODE_POS || !reached(i)) {
      idleSince[i] = now;
      continue;
    }
    if ((uint32_t)(now - idleSince[i]) >= IDLE_OFF_MS[i]) {
      digitalWrite(cfg[i].ena, !ENA_ENABLE_LEVEL);
      axEnabled[i] = false;
    }
  }
}

// ---------------- motion commands ----------------
static void commandSteps(int i, int32_t target, float speedRadS, float accelRadS2, uint8_t mode) {
  AxisRT& r = rt[i];
  if (!axEnabled[i]) {
    if (mode == MODE_POS && abs((int)(target - r.target)) <= 3) return;
    driverOn(i);
  }
  float s = spr(i);
  r.vmax = speedRadS * s;
  r.amax = accelRadS2 * s;
  r.target = target;
  r.mode = mode;
}

static bool reached(int i) { return rt[i].pos == rt[i].target && fabsf(rt[i].velPub) < 1.0f; }

static void stopAll() {
  for (int i = 0; i < NAX; i++) {
    AxisRT& r = rt[i];
    float v = r.velPub, a = r.amax;
    int32_t d = (a > 0) ? (int32_t)lroundf(v * v / (2.0f * a)) : 0;
    r.mode = MODE_POS;
    r.target = r.pos + (v >= 0 ? d : -d);
  }
}

static void moveJointTo(int i, float q) {
  const AxisCfg& c = cfg[i];
  if (q < c.qLower) q = c.qLower;
  if (q > c.qUpper) q = c.qUpper;
  float cc = (q - c.qSwitch) * c.m;
  rt[i].guard = true;
  commandSteps(i, posZero[i] + (int32_t)lroundf(cc * spr(i)), c.vMax * g_speedScale, c.aMax * g_speedScale, MODE_POS);
}

static void setMotors(bool on) {
  for (int i = 0; i < NAX; i++) {
    rt[i].target = rt[i].pos;
    digitalWrite(cfg[i].ena, on ? ENA_ENABLE_LEVEL : !ENA_ENABLE_LEVEL);
    axEnabled[i] = on;
    idleSince[i] = millis();
    if (!on) axisHomed[i] = false;
  }
  g_motorsOn = on;
}

// ---------------- gripper ----------------
static void attachServo() {
  if (servoAttached) return;
  sendInfo("starting gripper servo PWM on GPIO%d", SERVO_PIN);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PIN, SERVO_FREQ_HZ, SERVO_RES_BITS);
#else
  ledcSetup(SERVO_LEDC_CH, SERVO_FREQ_HZ, SERVO_RES_BITS);
  ledcAttachPin(SERVO_PIN, SERVO_LEDC_CH);
#endif
  servoAttached = true;
}

static void servoWriteUs(int us) {
  uint32_t duty = (uint32_t)((uint64_t)us * ((1u << SERVO_RES_BITS) - 1) / (1000000u / SERVO_FREQ_HZ));
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PIN, duty);
#else
  ledcWrite(SERVO_LEDC_CH, duty);
#endif
}

static void setGripper(float g) {
  if (g < 0) g = 0;
  if (g > GRIP_MAX_M) g = GRIP_MAX_M;
  gripTarget = g;
  if (!gripActive) { gripPos = g; gripActive = true; }
  attachServo();
}

static void slewGripper(float dt) {
  if (!gripActive) return;
  float stepM = GRIP_SPEED * dt;
  if (gripPos < gripTarget) gripPos = fminf(gripPos + stepM, gripTarget);
  else                      gripPos = fmaxf(gripPos - stepM, gripTarget);
  int us = SERVO_US_AT_0 + (int)lroundf((SERVO_US_AT_MAX - SERVO_US_AT_0) * gripPos / GRIP_MAX_M);
  if (us != lastServoUs) { servoWriteUs(us); lastServoUs = us; }
}

// ---------------- homing ----------------
static bool waitFor(const std::function<bool()>& done, uint32_t timeoutMs) {
  uint32_t t0 = millis();
  while (!done()) {
    pump();
    if (g_fault || g_abort) return false;
    if ((uint32_t)(millis() - t0) > timeoutMs) return false;
    vTaskDelay(1);
  }
  return true;
}

static uint32_t travelMs(float rad, float speed) { return (uint32_t)(rad / speed * 1500.0f) + 3000; }

static bool homeFail(int i, const char* why) {
  stopAll();
  if (g_abort) sendFault("homing of %s aborted", cfg[i].name);
  else raiseFault("homing %s: %s", cfg[i].name, why);
  return false;
}

static bool homeAxis(int i) {
  AxisRT& r = rt[i];
  const AxisCfg& c = cfg[i];
  const float s = spr(i);
  axisHomed[i] = false;
  r.guard = false;
  sendInfo("homing %s", c.name);

  if (r.swPressed) {
    commandSteps(i, r.pos + (int32_t)lroundf(0.30f * s), c.homeFast, c.aMax, MODE_POS);
    if (!waitFor([&] { return !r.swPressed; }, travelMs(0.30f, c.homeFast)))
      return homeFail(i, "switch still pressed after moving 0.3 rad away from it");
    commandSteps(i, r.pos + (int32_t)lroundf(0.05f * s), c.homeFast, c.aMax, MODE_POS);
    if (!waitFor([&] { return reached(i); }, travelMs(0.05f, c.homeFast)))
      return homeFail(i, "moving off the switch timed out");
  }

  const float range = (c.qUpper - c.qLower) + 1.0f;
  const int32_t p0 = encPosAt[i];
  const int32_t e0 = encCounts[i];
  bool encBad = false;
  r.triggered = false;
  commandSteps(i, r.pos - (int32_t)lroundf(range * s), c.homeFast, c.aMax, MODE_SEEK);
  bool ok = waitFor([&] {
    if (r.triggered || reached(i)) return true;
    int32_t moved = p0 - encPosAt[i];
    if (moved > (int32_t)motorStepsPerRev(i)) {
      float expected = moved * countsPerStep(i);
      float seen = -(float)c.encSign * (float)(encCounts[i] - e0);
      if (seen < 0.5f * expected) { encBad = true; return true; }
    }
    return false;
  }, travelMs(range, c.homeFast));
  if (encBad) {
    char why[100];
    snprintf(why, sizeof(why), "encoder on mux channel %d does not follow the motor (check muxCh / encSign)", c.muxCh);
    return homeFail(i, why);
  }
  if (!ok) return homeFail(i, "fast approach timed out");
  if (!r.triggered) return homeFail(i, "switch not found within the joint range");

  commandSteps(i, r.pos + (int32_t)lroundf(0.04f * s), c.homeFast, c.aMax, MODE_POS);
  if (!waitFor([&] { return reached(i); }, travelMs(0.04f, c.homeFast))) return homeFail(i, "back-off timed out");
  if (r.swPressed) {
    commandSteps(i, r.pos + (int32_t)lroundf(0.10f * s), c.homeSlow, c.aMax, MODE_POS);
    if (!waitFor([&] { return !r.swPressed; }, travelMs(0.10f, c.homeSlow))) return homeFail(i, "switch does not release");
  }
  r.triggered = false;
  commandSteps(i, r.pos - (int32_t)lroundf(0.20f * s), c.homeSlow, c.aMax, MODE_SEEK);
  if (!waitFor([&] { return r.triggered || reached(i); }, travelMs(0.20f, c.homeSlow)))
    return homeFail(i, "slow approach timed out");
  if (!r.triggered) return homeFail(i, "switch not found on the slow approach");

  posZero[i] = r.trigPos;
  uint32_t t0 = millis();
  waitFor([&] { return (uint32_t)(millis() - t0) > 60; }, 300);
  encZero[i] = (float)encCounts[i] - (float)c.encSign * (float)(encPosAt[i] - posZero[i]) * countsPerStep(i);
  axisHomed[i] = true;

  commandSteps(i, posZero[i] + (int32_t)lroundf(c.backoff * s), c.homeFast, c.aMax, MODE_POS);
  if (!waitFor([&] { return reached(i); }, travelMs(c.backoff + 0.05f, c.homeFast))) {
    axisHomed[i] = false;
    return homeFail(i, "moving to the rest position timed out");
  }
  r.guard = true;
  sendInfo("%s homed", c.name);
  return true;
}

static bool homingAllowed() {
  if (g_fault)    { sendFault("clear the fault with R first"); return false; }
  if (!g_motorsOn) { sendFault("motors are off, send M 1"); return false; }
  return true;
}

static void homeAll() {
  if (!homingAllowed()) return;
  g_homingActive = true;
  g_abort = false;
  for (int k = 0; k < NAX; k++) if (!homeAxis(HOMING_ORDER[k])) break;
  g_homingActive = false;
  g_abort = false;
  if (allHomed()) sendInfo("HOMED");
}

static void homeSingle(int i) {
  if (!homingAllowed()) return;
  g_homingActive = true;
  g_abort = false;
  homeAxis(i);
  g_homingActive = false;
  g_abort = false;
  if (allHomed()) sendInfo("HOMED");
}

// ---------------- commands ----------------
static void notReadyWarning() {
  if ((uint32_t)(millis() - tWarn) < 2000) return;
  tWarn = millis();
  if (g_fault) sendFault("in fault state: ignoring motion commands (send R, then H)");
  else sendFault("not homed: ignoring motion commands (send H)");
}

static void printConfig() {
  sendInfo("mux 0x%02X, motors %s, speed scale %.2f, %s", muxAddr, g_motorsOn ? "on" : "off", g_speedScale,
           g_fault ? "FAULT" : (allHomed() ? "ready" : "not homed"));
  if (g_fault) sendFault("%s", g_faultMsg[0] ? g_faultMsg : "limit switch hit while moving");
  for (int i = 0; i < NAX; i++) {
    const AxisCfg& c = cfg[i];
    sendInfo("%d %-10s ENA%d DIR%d PUL%d SW%d(%s) mux%d dir%+d enc%+d ratio %.2f limits %.2f..%.2f home %s drv %s q=%.3f backoff %.2f",
             i, c.name, c.ena, c.dir, c.pul, c.sw, rt[i].swPressed ? "pressed" : "open", c.muxCh, c.dirSign,
             c.encSign, c.ratio, c.qLower, c.qUpper, axisHomed[i] ? "yes" : "no", axEnabled[i] ? "hold" : "released", reportedQ(i), c.backoff);
  }
  sendInfo("gripper: %s, %.4f m (servo %d..%d us)", gripActive ? "active" : "idle", gripPos, SERVO_US_AT_0, SERVO_US_AT_MAX);
}

static void handleCommand(char* s) {
  char cmd = s[0];
  char* p = s + 1;
  switch (cmd) {
    case 'H': {
      char* end;
      long idx = strtol(p, &end, 10);
      if (end == p) homeAll();
      else if (idx >= 0 && idx < NAX) homeSingle((int)idx);
      else sendFault("H: joint index must be 0..4");
      break;
    }
    case 'P': {
      float v[6];
      int n = 0;
      char* q = p;
      while (n < 6) {
        char* end;
        float f = strtof(q, &end);
        if (end == q) break;
        v[n++] = f;
        q = end;
      }
      if (n != 6) { sendFault("P needs 6 numbers"); break; }
      if (g_fault || !allHomed()) { notReadyWarning(); break; }
      for (int i = 0; i < NAX; i++) moveJointTo(i, v[i]);
      setGripper(v[5]);
      break;
    }
    case 'A': {
      char* end;
      long i = strtol(p, &end, 10);
      float q = strtof(end, nullptr);
      if (i < 0 || i >= NAX) { sendFault("A: joint index must be 0..4"); break; }
      if (g_fault || !axisHomed[i]) { sendFault("A: %s is not homed", cfg[i].name); break; }
      moveJointTo((int)i, q);
      sendInfo("%s -> %.3f rad", cfg[i].name, q);
      break;
    }
    case 'X':
      stopAll();
      sendInfo("stopped");
      break;
    case 'R':
      for (int i = 0; i < NAX; i++) {
        rt[i].target = rt[i].pos;
        rt[i].mode = MODE_POS;
        rt[i].guard = false;
        axisHomed[i] = false;
      }
      g_faultAxis = -1;
      g_faultMsg[0] = 0;
      g_faultReported = false;
      g_fault = false;
      sendInfo("fault cleared: home again with H");
      break;
    case 'M':
      setMotors(atoi(p) != 0);
      sendInfo("motors %s", g_motorsOn ? "on" : "off (homing lost)");
      break;
    case 'G': {
      int us = atoi(p);
      if (us < 500 || us > 2500) { sendFault("G: pulse must be 500..2500 us"); break; }
      attachServo();
      gripActive = false;
      servoWriteUs(us);
      lastServoUs = us;
      sendInfo("servo %d us", us);
      break;
    }
    case '?':
      printConfig();
      break;
    case 'V': {
      float v = strtof(p, nullptr);
      if (v < 0.05f || v > 1.0f) { sendFault("V: speed scale must be 0.05..1.0"); break; }
      g_speedScale = v;
      sendInfo("speed scale %.2f", g_speedScale);
      break;
    }
    case 'E':   // encoder diagnostics: angle from encoder vs step count
      for (int i = 0; i < NAX; i++) {
        sendInfo("%-10s enc %+.4f  steps %+.4f  (joint rad from switch)  raw %4d  counts %ld  %s",
                 cfg[i].name, cEnc(i), cStepsNow(i), encLastRaw[i], (long)encCounts[i],
                 axisHomed[i] ? "homed" : "not homed");
      }
      break;
    case 'T': {
      float t = strtof(p, nullptr);
      if (t < 0.0f) { sendFault("T: tolerance must be >= 0"); break; }
      g_trackTol = t;
      if (t == 0.0f) sendInfo("TRACKING CHECK DISABLED");
      else sendInfo("tracking tolerance %.2f motor-rad", t);
      break;
    }
    case 'Q':
      g_quiet = !g_quiet;
      sendInfo("J lines %s", g_quiet ? "off" : "on");
      break;
    default:
      sendFault("unknown command '%c' (send ? for help)", cmd);
  }
}

static char lineBuf[160];
static size_t lineLen = 0;

static void onLine(char* s) {
  if (g_homingActive) {
    if (s[0] == 'X') { g_abort = true; stopAll(); }
    else if (s[0] != 'P') sendInfo("busy homing (send X to abort)");
    return;
  }
  handleCommand(s);
}

static void pollSerial() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      lineBuf[lineLen] = 0;
      size_t len = lineLen;
      lineLen = 0;
      if (len) onLine(lineBuf);
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = ch;
    }
  }
}

static void sendState() {
  if (g_quiet) return;
#if !(ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE)
  if (Serial.availableForWrite() < 80) return;
#endif
  int st = g_fault ? 3 : (g_homingActive ? 1 : (allHomed() ? 2 : 0));
  Serial.printf("J %d %.4f %.4f %.4f %.4f %.4f %.4f\n", st,
                reportedQ(0), reportedQ(1), reportedQ(2), reportedQ(3), reportedQ(4), gripPos);
}

static void reportFault() {
  if (!g_fault || g_faultReported) return;
  if (g_faultMsg[0] == 0 && g_faultAxis >= 0)
    snprintf(g_faultMsg, sizeof(g_faultMsg), "%s hit its homing switch while moving: all motion stopped", cfg[g_faultAxis].name);
  sendFault("%s. Send R, then H to re-home.", g_faultMsg);
  g_faultReported = true;
}

static void updateLed(uint32_t now) {
  bool on;
  if (g_fault)              on = (now / 100) % 2;
  else if (g_homingActive)  on = (now / 250) % 2;
  else if (allHomed())      on = true;
  else                      on = (now / 1000) % 2;
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

static void pump() {
  pollSerial();
  uint32_t now = millis();
  if ((uint32_t)(now - tEnc) >= 10) {
    float dt = fminf((float)(uint32_t)(now - tEnc) * 0.001f, 0.05f);
    tEnc = now;
    readEncoders();
    checkTracking();
    releaseIdleDrivers(now);
    slewGripper(dt);
  }
  if ((uint32_t)(now - tState) >= 20) {
    tState = now;
    sendState();
  }
  reportFault();
  updateLed(now);
}

static void commsTask(void*) {
  vTaskDelay(pdMS_TO_TICKS(300));
  sendInfo("arm firmware ready. Send H to home, ? for status.");
  if (!muxAddr) raiseFault("I2C multiplexer not found (check SDA=GPIO39, SCL=GPIO38 and its power)");
  for (;;) {
    pump();
    vTaskDelay(1);
  }
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(0);
#endif
  for (int i = 0; i < NAX; i++) {
    pinMode(cfg[i].ena, OUTPUT);
    digitalWrite(cfg[i].ena, ENA_ENABLE_LEVEL);
    pinMode(cfg[i].dir, OUTPUT);
    digitalWrite(cfg[i].dir, LOW);
    pinMode(cfg[i].pul, OUTPUT);
    digitalWrite(cfg[i].pul, LOW);
    gpio_set_drive_capability((gpio_num_t)cfg[i].pul, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability((gpio_num_t)cfg[i].dir, GPIO_DRIVE_CAP_3);
    gpio_set_drive_capability((gpio_num_t)cfg[i].ena, GPIO_DRIVE_CAP_3);
    pinMode(cfg[i].sw, INPUT);
    encLastRaw[i] = -1;
    encFails[i] = 0;
    encValid[i] = false;
    posZero[i] = 0;
    encZero[i] = 0;
  }
  pinMode(LED_PIN, OUTPUT);

  // --- I2C BUS RECOVERY: Clock out any stuck slave devices holding SDA low ---
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, OUTPUT);
  for (int i = 0; i < 9; i++) {
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(5);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(5);
  }
  // --------------------------------------------------------------------------

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK);
  Wire.setTimeOut(3);   // 3 ms timeout prevents bus lockups

  for (uint8_t a = 0x70; a <= 0x77; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { muxAddr = a; break; }
  }

  disableCore1WDT();
  xTaskCreatePinnedToCore(commsTask, "comms", 8192, nullptr, 2, nullptr, 0);
}