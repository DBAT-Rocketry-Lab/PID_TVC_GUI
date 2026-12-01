// =====================================================================
// TVC single-file sketch - UNLOADED BENCH-TEST PROTOTYPE ONLY
// MPU6050 (gyro + accel) -> complementary filter -> PID -> 2 gimbal servos
// ESP32, Arduino framework. Uses only libraries bundled with the ESP32 core
// (Wire, WiFi, ArduinoOTA). OTA updates are accepted only while disarmed.
//
// NOT flight-ready. Model parameters, gains and thrust curve below are
// PLACEHOLDERS and have NOT been validated experimentally.
//
// Protocol, same over USB serial (115200 baud) and Wi-Fi (TCP port 3333),
// newline-terminated, one JSON object/line out:
//   In : CALIBRATE | ARM | DISARM | PING  (exact, upper-case)
//   If armed over Wi-Fi and nothing is received for 2 s, the sketch disarms.
//   Out: {"type":"ack",...} {"type":"event",...} {"type":"telemetry",...}
//        {"type":"error",...}
// See the accompanying documentation for field details.
//
// Rocket frame: Z = longitudinal axis (up on the pad), X and Y lateral.
//   roll  = right-hand rotation about rocket X
//   pitch = right-hand rotation about rocket Y
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <lwip/sockets.h>
#include <errno.h>

// ------------------------------ PINS ---------------------------------
static const int PIN_SDA         = 21;
static const int PIN_SCL         = 23;
static const int PIN_SERVO_PITCH = 18;
static const int PIN_SERVO_ROLL  = 19;

// ---------------------------- WIFI / OTA -----------------------------
// Do not push real passwords to a public repository.
static const char *WIFI_SSID     = "dogra";       // 2.4 GHz network required
static const char *WIFI_PASSWORD = "nomnom123";
static const char *OTA_HOSTNAME  = "tvc-esp32";
static const char *OTA_PASSWORD  = "tvc-ota-123"; // asked for on network upload
static const uint32_t OTA_POLL_MS = 50;
static const uint16_t NET_PORT            = 3333;   // GUI connects here
static const uint32_t NET_POLL_MS         = 10;
static const uint32_t NET_ARM_TIMEOUT_MS  = 2000;   // armed + silent link -> disarm
static const uint32_t NET_IDLE_TIMEOUT_MS = 5000;   // silent client -> dropped
static const size_t   NET_TX_SIZE         = 1024;

// --------------------------- LOOP / COMMS ----------------------------
static const int      LOOP_HZ           = 200;
static const uint32_t LOOP_PERIOD_US    = 1000000UL / LOOP_HZ;
static const float    DT                = 1.0f / LOOP_HZ;      // nominal, seconds
static const long     SERIAL_BAUD       = 115200;
static const int      TELEMETRY_HZ      = 20;                  // 10..20 Hz
static const uint32_t TELEMETRY_PERIOD_US = 1000000UL / TELEMETRY_HZ;
static const size_t   RX_BUF_SIZE       = 32;
static const uint32_t RX_TIMEOUT_MS     = 1000;                // drop stale partial line

// ------------------- SENSOR -> ROCKET AXIS MAPPING -------------------
// VERIFY ON YOUR HARDWARE. Rocket axis i takes sensor axis
// ROCKET_AXIS_SRC[i] (0=X, 1=Y, 2=Z) multiplied by ROCKET_AXIS_SIGN[i].
// Applied to BOTH accelerometer and gyroscope.
// Rocket axis index: 0 = X (roll axis), 1 = Y (pitch axis), 2 = Z (longitudinal, up).
// Default = identity (sensor Z points along the rocket's long axis, up).
static const int   ROCKET_AXIS_SRC[3]  = {0, 1, 2};
static const float ROCKET_AXIS_SIGN[3] = {+1.0f, +1.0f, +1.0f};

// ------------------------- SERVO / GIMBAL ----------------------------
static const float SERVO_CENTER_DEG   = 90.0f;
static const float MAX_DEFLECTION_DEG = 8.0f;    // MECHANICAL gimbal limit
static const float SOFT_LIMIT_DEG     = 5.0f;    // SOFTWARE limit (bench), <= mechanical
static const float SERVO_PER_GIMBAL   = 3.0f;    // servo deg per gimbal deg (linkage ratio)
static const float SERVO_MIN_DEG      = 0.0f;
static const float SERVO_MAX_DEG      = 180.0f;
static const int   SERVO_US_MIN       = 1000;    // pulse at 0 deg
static const int   SERVO_US_MAX       = 2000;    // pulse at 180 deg
static const float PITCH_SERVO_DIR    = +1.0f;   // VERIFY: flip if servo moves wrong way
static const float ROLL_SERVO_DIR     = +1.0f;   // VERIFY: flip if servo moves wrong way

// ---------------- PLACEHOLDER VEHICLE MODEL (NOT VALIDATED) ----------
static const float L_M      = 0.30f;    // PLACEHOLDER: CG to gimbal pivot (m)
static const float I_KGM2   = 0.020f;   // PLACEHOLDER: inertia about CG (kg m^2)
static const float F_MIN_N  = 2.0f;     // PLACEHOLDER: below this, no authority

// PLACEHOLDER thrust curve: (time since ARM [s], thrust [N]). Constant 15 N.
// Unloaded bench has no real thrust; this only scales torque->angle.
struct ThrustPt { float t; float F; };
static const ThrustPt THRUST_CURVE[] = {
  {0.0f, 15.0f}, {10.0f, 15.0f}
};
static const int THRUST_N = sizeof(THRUST_CURVE) / sizeof(THRUST_CURVE[0]);

// PID gains. Output is torque (N*m); error is in deg, rate in deg/s.
// Temporary values: P only. NOT tuned.
static const float RAD2DEG  = 57.2957795f;
static const float KP_START = 1.0f;     // N*m per deg
static const float KI_START = 0.0f;     // N*m per deg*s
static const float KD_START = 0.0f;     // N*m per deg/s

static const float D_FILTER_ALPHA  = 0.3f;    // 0..1, higher = less filtering
static const float INTEGRAL_LIMIT  = 20.0f;   // deg*s
static const float TORQUE_LIMIT_NM = 2.0f;    // output saturation

// ---------------------- ATTITUDE ESTIMATOR ---------------------------
// angle = A*(angle + rate*dt) + (1-A)*accel_angle   (small-angle model)
static const float COMP_ALPHA       = 0.98f;  // time constant ~ A*dt/(1-A) = ~0.25 s
static const float ACCEL_GATE_MIN_G = 0.80f;  // ignore accel correction if |a| outside
static const float ACCEL_GATE_MAX_G = 1.20f;  //   this band (dynamic acceleration)

// --------------------------- CALIBRATION -----------------------------
static const uint16_t CAL_SETTLE_SAMPLES   = 40;    // discarded (0.2 s)
static const uint16_t CAL_SAMPLES          = 400;   // averaged (2 s at 200 Hz)
static const float CAL_GYRO_STD_MAX_DPS    = 1.0f;  // motion check
static const float CAL_ACCEL_STD_MAX_G     = 0.05f; // motion/vibration check
static const float CAL_GYRO_BIAS_MAX_DPS   = 30.0f; // sanity on bias
static const float CAL_ACCEL_MAG_MIN_G     = 0.90f; // gravity magnitude sanity
static const float CAL_ACCEL_MAG_MAX_G     = 1.10f;
static const float CAL_MAX_TILT_DEG        = 10.0f; // rocket Z must be this close to vertical

// ---------------------------- MPU6050 --------------------------------
static const uint8_t MPU_ADDR          = 0x68;
static const uint8_t REG_SMPLRT_DIV    = 0x19;
static const uint8_t REG_CONFIG        = 0x1A;
static const uint8_t REG_GYRO_CONFIG   = 0x1B;
static const uint8_t REG_ACCEL_CONFIG  = 0x1C;
static const uint8_t REG_ACCEL_XOUT_H  = 0x3B;   // 14-byte burst: accel, temp, gyro
static const uint8_t REG_PWR_MGMT_1    = 0x6B;
static const float   GYRO_LSB_PER_DPS  = 65.5f;    // FS = +-500 dps
static const float   ACCEL_LSB_PER_G   = 16384.0f; // FS = +-2 g
static const int     MPU_MAX_CONSEC_FAILS = 3;     // consecutive read failures -> FAULT

// =====================================================================
// TYPES
// Keep these ABOVE the first function. The Arduino IDE auto-generates
// function prototypes and inserts them just before the first function,
// so every type used in a function signature must already be declared.
// =====================================================================
struct PID {
  float Kp, Ki, Kd;
  float alpha;
  float integralLimit;
  float outLimit;
  float integral;
  float dFiltered;
  float lastP, lastI, lastD;
};

struct ImuSample {
  float acc[3];   // g,   rocket frame
  float gyr[3];   // dps, rocket frame
};

enum State : uint8_t { ST_UNCALIBRATED, ST_CALIBRATING, ST_READY, ST_ARMED, ST_FAULT };

struct LineRx {                 // one line assembler per input channel
  char     buf[RX_BUF_SIZE];
  size_t   len;
  bool     overflow;
  uint32_t lastByteMs;
};

// =====================================================================
// HELPERS
// =====================================================================
static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// =====================================================================
// PID
// =====================================================================
static void pidInit(PID &p, float kp, float ki, float kd) {
  p.Kp = kp; p.Ki = ki; p.Kd = kd;
  p.alpha = D_FILTER_ALPHA;
  p.integralLimit = INTEGRAL_LIMIT;
  p.outLimit = TORQUE_LIMIT_NM;
  p.integral = 0; p.dFiltered = 0;
  p.lastP = p.lastI = p.lastD = 0;
}

static void pidReset(PID &p) {
  p.integral = 0;
  p.dFiltered = 0;
  p.lastP = p.lastI = p.lastD = 0;
}

// Returns desired correcting torque (N*m). angle/setpoint in deg, rate in deg/s.
static float pidUpdate(PID &p, float setpoint, float angle, float rate, float dt) {
  float error = setpoint - angle;

  float P = p.Kp * error;

  // Derivative on measurement (gyro rate), low-pass filtered. d(error)/dt = -rate.
  float dRaw = -rate;
  p.dFiltered += p.alpha * (dRaw - p.dFiltered);
  float D = p.Kd * p.dFiltered;

  // Integral with clamp + conditional anti-windup
  float iCand = clampf(p.integral + error * dt, -p.integralLimit, p.integralLimit);
  float I = p.Ki * iCand;

  float uUnsat = P + I + D;
  float u = clampf(uUnsat, -p.outLimit, p.outLimit);

  bool saturated = (u != uUnsat);
  bool unwinding = (error > 0) != (uUnsat > 0);
  if (!saturated || unwinding) p.integral = iCand;

  p.lastP = P; p.lastI = I; p.lastD = D;
  return u;
}

// ------------------- thrust curve + torque -> gimbal -----------------
static float thrustAt(float t) {
  if (t <= THRUST_CURVE[0].t) return THRUST_CURVE[0].F;
  for (int i = 1; i < THRUST_N; i++) {
    if (t <= THRUST_CURVE[i].t) {
      float t0 = THRUST_CURVE[i - 1].t, t1 = THRUST_CURVE[i].t;
      float f0 = THRUST_CURVE[i - 1].F, f1 = THRUST_CURVE[i].F;
      return f0 + (f1 - f0) * (t - t0) / (t1 - t0);
    }
  }
  return THRUST_CURVE[THRUST_N - 1].F;
}

// Model: I*theta_ddot = -tau, tau = F*L*sin(delta).
// PID output u is the desired restoring torque, so tau_cmd = -u.
// Limit = smaller of mechanical and software limits.
static float torqueToGimbalDeg(float u, float F) {
  if (F < F_MIN_N) return 0.0f;
  float tauCmd = -u;
  float ratio = clampf(tauCmd / (L_M * F), -1.0f, 1.0f);
  float delta = asinf(ratio) * RAD2DEG;
  float lim = fminf(MAX_DEFLECTION_DEG, SOFT_LIMIT_DEG);
  return clampf(delta, -lim, lim);
}

// =====================================================================
// PLATFORM: MPU6050 (accel + gyro, burst read, mapped to rocket frame)
// =====================================================================
static bool g_wireStarted = false;

static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool mpuInit() {
  if (!g_wireStarted) {
    Wire.begin(PIN_SDA, PIN_SCL);
    Wire.setClock(400000);
    Wire.setTimeOut(5);                     // ms, so a stuck bus can't hang the loop
    g_wireStarted = true;
  }
  bool ok = true;
  ok &= mpuWrite(REG_PWR_MGMT_1, 0x00);     // wake
  delay(50);
  ok &= mpuWrite(REG_SMPLRT_DIV, 4);        // 1 kHz/(1+4) = 200 Hz
  ok &= mpuWrite(REG_CONFIG, 0x03);         // DLPF ~42 Hz
  ok &= mpuWrite(REG_GYRO_CONFIG, 0x08);    // +-500 dps
  ok &= mpuWrite(REG_ACCEL_CONFIG, 0x00);   // +-2 g
  return ok;
}

// Returns false on I2C failure or an obviously invalid frame.
static bool mpuRead(ImuSample &out) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;

  uint8_t raw[14];
  bool allZero = true, allFF = true;
  for (int i = 0; i < 14; i++) {
    raw[i] = (uint8_t)Wire.read();
    if (raw[i] != 0x00) allZero = false;
    if (raw[i] != 0xFF) allFF = false;
  }
  if (allZero || allFF) return false;       // dead/floating bus or sleeping sensor

  float sAcc[3], sGyr[3];
  for (int i = 0; i < 3; i++) {
    sAcc[i] = (int16_t)((raw[2 * i] << 8) | raw[2 * i + 1]) / ACCEL_LSB_PER_G;
    sGyr[i] = (int16_t)((raw[8 + 2 * i] << 8) | raw[9 + 2 * i]) / GYRO_LSB_PER_DPS;
  }
  for (int i = 0; i < 3; i++) {
    out.acc[i] = ROCKET_AXIS_SIGN[i] * sAcc[ROCKET_AXIS_SRC[i]];
    out.gyr[i] = ROCKET_AXIS_SIGN[i] * sGyr[ROCKET_AXIS_SRC[i]];
  }
  return true;
}

// =====================================================================
// PLATFORM: servos via LEDC (50 Hz, 14-bit)
// The LEDC peripheral keeps outputting the last duty on its own, so
// "holding position" while disarmed simply means NOT writing new duty.
// =====================================================================
static const int SERVO_FREQ = 50;
static const int SERVO_RES  = 14;
static const int CH_PITCH   = 0;
static const int CH_ROLL    = 1;

static float g_servoPitchDeg = SERVO_CENTER_DEG;   // last commanded (servo degrees)
static float g_servoRollDeg  = SERVO_CENTER_DEG;

static void servoAttach(int pin, int ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcAttach(pin, SERVO_FREQ, SERVO_RES);
#else
  ledcSetup(ch, SERVO_FREQ, SERVO_RES);
  ledcAttachPin(pin, ch);
#endif
}

// Writes the duty and returns the (clamped) angle actually commanded.
static float servoWriteDeg(int pin, int ch, float deg) {
  deg = clampf(deg, SERVO_MIN_DEG, SERVO_MAX_DEG);
  float us = SERVO_US_MIN + (deg / 180.0f) * (SERVO_US_MAX - SERVO_US_MIN);
  uint32_t duty = (uint32_t)(us / 20000.0f * ((1 << SERVO_RES) - 1));
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
  return deg;
}

// Called ONCE from setup() at boot. Never called while running/disarmed.
static void servosInitNeutral() {
  g_servoPitchDeg = servoWriteDeg(PIN_SERVO_PITCH, CH_PITCH, SERVO_CENTER_DEG);
  g_servoRollDeg  = servoWriteDeg(PIN_SERVO_ROLL,  CH_ROLL,  SERVO_CENTER_DEG);
}

// Called ONLY from the ARMED control path.
static void servosCommand(float deltaPitchDeg, float deltaRollDeg) {
  g_servoPitchDeg = servoWriteDeg(PIN_SERVO_PITCH, CH_PITCH,
      SERVO_CENTER_DEG + PITCH_SERVO_DIR * deltaPitchDeg * SERVO_PER_GIMBAL);
  g_servoRollDeg  = servoWriteDeg(PIN_SERVO_ROLL, CH_ROLL,
      SERVO_CENTER_DEG + ROLL_SERVO_DIR * deltaRollDeg * SERVO_PER_GIMBAL);
}

// =====================================================================
// SYSTEM STATE
// =====================================================================
static State g_state = ST_FAULT;

static inline bool isCalibrated() { return g_state == ST_READY || g_state == ST_ARMED; }
static inline bool isArmed()      { return g_state == ST_ARMED; }

static const char *stateName(State s) {
  switch (s) {
    case ST_UNCALIBRATED: return "UNCALIBRATED";
    case ST_CALIBRATING:  return "CALIBRATING";
    case ST_READY:        return "READY";
    case ST_ARMED:        return "ARMED";
    default:              return "FAULT";
  }
}

static PID pidPitch, pidRoll;
static float g_tauPitch = 0, g_tauRoll = 0;   // last PID output (N*m), valid while ARMED
static uint32_t g_armTimeMs = 0;
static int g_readFails = 0;

// Estimator state (valid only when calibrated)
static float pitchDeg = 0, rollDeg = 0, pitchRate = 0, rollRate = 0;
static float gyroBias[3] = {0, 0, 0};          // rocket frame, dps
static float pitchRefDeg = 0, rollRefDeg = 0;  // accel angles at calibration
static float g_calTiltDeg = 0;

// =====================================================================
// WIFI LINK: one TCP client. Sending never blocks the control loop.
// =====================================================================
static WiFiServer g_server(NET_PORT);
static WiFiClient g_client;
static bool       g_serverStarted = false;
static bool       g_netActive     = false;
static bool       g_armedByNet    = false;
static uint32_t   g_netLastRxMs   = 0;
static LineRx     g_netRx         = {};
static char       g_netTx[NET_TX_SIZE];
static size_t     g_netTxLen      = 0;

static void netDrop() {
  g_client.stop();
  g_netActive = false;
  g_netTxLen = 0;
  g_netRx = {};
}

static void netFlush() {
  if (!g_netActive || g_netTxLen == 0) return;
  int n = lwip_send(g_client.fd(), g_netTx, g_netTxLen, MSG_DONTWAIT);
  if (n > 0) {
    g_netTxLen -= (size_t)n;
    memmove(g_netTx, g_netTx + n, g_netTxLen);
  } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
    netDrop();
  }
}

static void netQueue(const char *buf, size_t len) {
  if (!g_netActive || len > NET_TX_SIZE - g_netTxLen) return;   // drop whole line
  memcpy(g_netTx + g_netTxLen, buf, len);
  g_netTxLen += len;
  netFlush();
}

// =====================================================================
// OUTPUT (JSON lines, to USB serial and the Wi-Fi client)
// =====================================================================
static void emitLine(const char *buf, int len) {
  if (len <= 0) return;
  Serial.write((const uint8_t *)buf, (size_t)len);
  netQueue(buf, (size_t)len);
}

static void ackCalibrateOk() {
  char b[200];
  int n = snprintf(b, sizeof(b),
      "{\"type\":\"ack\",\"command\":\"CALIBRATE\",\"ok\":true,\"calibrated\":true,"
      "\"gyro_bias_dps\":[%.3f,%.3f,%.3f],\"tilt_deg\":%.2f}\n",
      gyroBias[0], gyroBias[1], gyroBias[2], g_calTiltDeg);
  emitLine(b, n);
}

static void ackCalibrateFail(const char *err) {
  char b[200];
  int n = snprintf(b, sizeof(b),
      "{\"type\":\"ack\",\"command\":\"CALIBRATE\",\"ok\":false,\"calibrated\":%s,"
      "\"error\":\"%s\"}\n", isCalibrated() ? "true" : "false", err);
  emitLine(b, n);
}

static void ackArm(bool ok, const char *err) {
  char b[160];
  int n;
  if (ok) n = snprintf(b, sizeof(b),
      "{\"type\":\"ack\",\"command\":\"ARM\",\"ok\":true,\"armed\":true}\n");
  else    n = snprintf(b, sizeof(b),
      "{\"type\":\"ack\",\"command\":\"ARM\",\"ok\":false,\"armed\":%s,\"error\":\"%s\"}\n",
      isArmed() ? "true" : "false", err);
  emitLine(b, n);
}

static void ackDisarm() {
  char b[96];
  int n = snprintf(b, sizeof(b),
      "{\"type\":\"ack\",\"command\":\"DISARM\",\"ok\":true,\"armed\":false}\n");
  emitLine(b, n);
}

static void sendEvent(const char *event, const char *message) {
  char b[200];
  int n = snprintf(b, sizeof(b),
      "{\"type\":\"event\",\"event\":\"%s\",\"message\":\"%s\",\"state\":\"%s\","
      "\"armed\":%s,\"calibrated\":%s}\n",
      event, message, stateName(g_state),
      isArmed() ? "true" : "false", isCalibrated() ? "true" : "false");
  emitLine(b, n);
}

static void sendError(const char *message) {
  char b[128];
  int n = snprintf(b, sizeof(b), "{\"type\":\"error\",\"error\":\"%s\"}\n", message);
  emitLine(b, n);
}

static void fmtNum(char *dst, size_t n, float v, bool valid) {
  if (valid && isfinite(v)) snprintf(dst, n, "%.2f", v);
  else                      snprintf(dst, n, "null");
}

// Non-blocking: if the TX buffer cannot hold the whole frame, skip it.
static void sendTelemetry() {
  bool valid = isCalibrated();
  char p[16], r[16], pr[16], rr[16], sp[16], sr[16], tp[16], tr[16];
  fmtNum(p,  sizeof(p),  pitchDeg,  valid);
  fmtNum(r,  sizeof(r),  rollDeg,   valid);
  fmtNum(pr, sizeof(pr), pitchRate, valid);
  fmtNum(rr, sizeof(rr), rollRate,  valid);
  fmtNum(sp, sizeof(sp), g_servoPitchDeg, true);
  fmtNum(sr, sizeof(sr), g_servoRollDeg,  true);
  if (isArmed()) {                        // PID only runs while ARMED
    snprintf(tp, sizeof(tp), "%.4f", g_tauPitch);
    snprintf(tr, sizeof(tr), "%.4f", g_tauRoll);
  } else {
    strcpy(tp, "null");
    strcpy(tr, "null");
  }

  char b[320];
  int n = snprintf(b, sizeof(b),
      "{\"type\":\"telemetry\",\"t_ms\":%lu,\"state\":\"%s\",\"calibrated\":%s,"
      "\"armed\":%s,\"fault\":%s,\"pitch\":%s,\"roll\":%s,\"pitch_rate\":%s,"
      "\"roll_rate\":%s,\"servo_pitch\":%s,\"servo_roll\":%s,"
      "\"tau_p\":%s,\"tau_r\":%s}\n",
      (unsigned long)millis(), stateName(g_state),
      valid ? "true" : "false", isArmed() ? "true" : "false",
      g_state == ST_FAULT ? "true" : "false", p, r, pr, rr, sp, sr, tp, tr);
  if (n <= 0 || n >= (int)sizeof(b)) return;
  if (Serial.availableForWrite() >= n)            // never block the control loop
    Serial.write((const uint8_t *)b, (size_t)n);
  netQueue(b, (size_t)n);
}

// =====================================================================
// FAULT HANDLING
// Servos are NOT moved on fault: no new commands are issued, the last
// commanded position is held.
// =====================================================================
static void enterFault(const char *message) {
  g_state = ST_FAULT;                 // also clears armed + calibrated
  pidReset(pidPitch);
  pidReset(pidRoll);
  sendEvent("FAULT", message);
}

// =====================================================================
// ATTITUDE ESTIMATOR: complementary filter (accel + gyro)
// =====================================================================
static void estimatorReset() {
  pitchDeg = 0; rollDeg = 0; pitchRate = 0; rollRate = 0;
}

static void estimatorUpdate(const ImuSample &s, float dt) {
  rollRate  = s.gyr[0] - gyroBias[0];     // rotation about rocket X
  pitchRate = s.gyr[1] - gyroBias[1];     // rotation about rocket Y

  float predRoll  = rollDeg  + rollRate  * dt;
  float predPitch = pitchDeg + pitchRate * dt;

  float ax = s.acc[0], ay = s.acc[1], az = s.acc[2];
  float mag = sqrtf(ax * ax + ay * ay + az * az);

  if (mag >= ACCEL_GATE_MIN_G && mag <= ACCEL_GATE_MAX_G) {
    float aRoll  = atan2f(ay, az) * RAD2DEG - rollRefDeg;
    float aPitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG - pitchRefDeg;
    rollDeg  = COMP_ALPHA * predRoll  + (1.0f - COMP_ALPHA) * aRoll;
    pitchDeg = COMP_ALPHA * predPitch + (1.0f - COMP_ALPHA) * aPitch;
  } else {
    rollDeg  = predRoll;                  // accel untrustworthy: gyro only
    pitchDeg = predPitch;
  }
}

// =====================================================================
// CALIBRATION (non-blocking: one sample per control tick)
// =====================================================================
static struct {
  uint16_t tick;
  uint16_t n;
  double sa[3], sa2[3], sg[3], sg2[3];
} cal;

static void calReset() {
  memset(&cal, 0, sizeof(cal));
}

// Returns nullptr on success (and commits results), else a reason string.
static const char *finishCalibration() {
  const double n = (double)cal.n;
  double mA[3], sA[3], mG[3], sG[3];
  for (int i = 0; i < 3; i++) {
    mA[i] = cal.sa[i] / n;
    mG[i] = cal.sg[i] / n;
    sA[i] = sqrt(fmax(cal.sa2[i] / n - mA[i] * mA[i], 0.0));
    sG[i] = sqrt(fmax(cal.sg2[i] / n - mG[i] * mG[i], 0.0));
  }
  for (int i = 0; i < 3; i++) {
    if (!isfinite(mA[i]) || !isfinite(mG[i])) return "invalid sensor data";
    if (sG[i] > CAL_GYRO_STD_MAX_DPS || sA[i] > CAL_ACCEL_STD_MAX_G)
      return "motion detected (hold still)";
  }
  float mag = (float)sqrt(mA[0] * mA[0] + mA[1] * mA[1] + mA[2] * mA[2]);
  if (mag < CAL_ACCEL_MAG_MIN_G || mag > CAL_ACCEL_MAG_MAX_G)
    return "gravity magnitude invalid";
  for (int i = 0; i < 3; i++)
    if (fabs(mG[i]) > CAL_GYRO_BIAS_MAX_DPS) return "gyro bias out of range";

  float tilt = acosf(clampf((float)mA[2] / mag, -1.0f, 1.0f)) * RAD2DEG;
  if (tilt > CAL_MAX_TILT_DEG)
    return "rocket Z axis not vertical (check mounting/axis map)";

  // Commit
  for (int i = 0; i < 3; i++) gyroBias[i] = (float)mG[i];
  float ax = (float)mA[0], ay = (float)mA[1], az = (float)mA[2];
  rollRefDeg  = atan2f(ay, az) * RAD2DEG;
  pitchRefDeg = atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG;
  g_calTiltDeg = tilt;
  estimatorReset();                        // current attitude := pitch 0, roll 0
  return nullptr;
}

static void failCalibration(bool i2cFault, const char *reason) {
  g_state = i2cFault ? ST_FAULT : ST_UNCALIBRATED;
  char msg[128];
  snprintf(msg, sizeof(msg), "Calibration failed: %s", reason);
  ackCalibrateFail(msg);
}

static void calibrationSample() {
  ImuSample s;
  if (!mpuRead(s)) { failCalibration(true, "MPU6050 read failed"); return; }

  if (++cal.tick <= CAL_SETTLE_SAMPLES) return;
  for (int i = 0; i < 3; i++) {
    cal.sa[i]  += s.acc[i];  cal.sa2[i] += (double)s.acc[i] * s.acc[i];
    cal.sg[i]  += s.gyr[i];  cal.sg2[i] += (double)s.gyr[i] * s.gyr[i];
  }
  if (++cal.n >= CAL_SAMPLES) {
    const char *err = finishCalibration();
    if (err) {
      failCalibration(false, err);
    } else {
      g_readFails = 0;
      g_state = ST_READY;                  // calibrated, DISARMED
      ackCalibrateOk();
    }
  }
}

// =====================================================================
// CONTROL STEP (called at LOOP_HZ)
// =====================================================================
static void controllerStep(float dt) {
  float t = (millis() - g_armTimeMs) * 0.001f;
  float F = thrustAt(t);

  g_tauPitch = pidUpdate(pidPitch, 0.0f, pitchDeg, pitchRate, dt);
  g_tauRoll  = pidUpdate(pidRoll,  0.0f, rollDeg,  rollRate,  dt);

  servosCommand(torqueToGimbalDeg(g_tauPitch, F), torqueToGimbalDeg(g_tauRoll, F));
}

static uint32_t g_lastStepUs = 0;

static void controlStep(uint32_t nowUs) {
  float dt = (uint32_t)(nowUs - g_lastStepUs) * 1e-6f;
  g_lastStepUs = nowUs;
  dt = clampf(dt, 0.5f * DT, 4.0f * DT);

  switch (g_state) {
    case ST_UNCALIBRATED:
    case ST_FAULT:
      return;                               // no sensor use, no servo output
    case ST_CALIBRATING:
      calibrationSample();
      return;
    default:                                // READY or ARMED
      break;
  }

  ImuSample s;
  if (!mpuRead(s)) {
    // Skip this cycle: no new control command is issued.
    if (++g_readFails >= MPU_MAX_CONSEC_FAILS) enterFault("MPU6050 communication failure");
    return;
  }
  g_readFails = 0;

  estimatorUpdate(s, dt);                   // runs while READY and ARMED
  if (isArmed()) controllerStep(dt);        // servos touched ONLY here
}

// =====================================================================
// COMMANDS
// =====================================================================
static void cmdCalibrate() {
  if (g_state == ST_ARMED)       { ackCalibrateFail("Must be disarmed to calibrate"); return; }
  if (g_state == ST_CALIBRATING) { ackCalibrateFail("Calibration already in progress"); return; }

  // From UNCALIBRATED, READY or FAULT. Previous calibration is discarded.
  pidReset(pidPitch);
  pidReset(pidRoll);
  g_state = ST_UNCALIBRATED;
  if (!mpuInit()) { failCalibration(true, "MPU6050 init failed"); return; }

  calReset();
  g_readFails = 0;
  g_state = ST_CALIBRATING;
  sendEvent("CALIBRATION_STARTED", "keep rocket still and vertical");
}

static void cmdArm(bool fromNet) {
  switch (g_state) {
    case ST_ARMED:        ackArm(true, nullptr); return;                 // idempotent
    case ST_READY:
      pidReset(pidPitch);
      pidReset(pidRoll);
      g_armTimeMs = millis();
      g_armedByNet = fromNet;
      g_tauPitch = g_tauRoll = 0;
      g_state = ST_ARMED;
      ackArm(true, nullptr);
      return;
    case ST_CALIBRATING:  ackArm(false, "Calibration in progress"); return;
    case ST_FAULT:        ackArm(false, "Fault active, recalibrate"); return;
    default:              ackArm(false, "Not calibrated"); return;
  }
}

static void cmdDisarm() {
  // Servos are intentionally NOT touched: last position is held.
  if (g_state == ST_ARMED) g_state = ST_READY;
  pidReset(pidPitch);
  pidReset(pidRoll);
  ackDisarm();
}

static void processCommand(const char *cmd, bool fromNet) {
  if      (strcmp(cmd, "CALIBRATE") == 0) cmdCalibrate();
  else if (strcmp(cmd, "ARM") == 0)       cmdArm(fromNet);
  else if (strcmp(cmd, "DISARM") == 0)    cmdDisarm();
  else if (strcmp(cmd, "PING") == 0)      return;      // keep-alive only
  else                                    sendError("Unknown command");
}

// Non-blocking line assembler. Only a complete '\n'-terminated line that
// exactly matches a command is executed.
static void rxExpire(LineRx &rx, uint32_t nowMs) {              // stale partial line
  if (rx.len > 0 && (nowMs - rx.lastByteMs) > RX_TIMEOUT_MS) {
    rx.len = 0;
    rx.overflow = false;
  }
}

static void rxByte(LineRx &rx, char c, uint32_t nowMs, bool fromNet) {
  rx.lastByteMs = nowMs;
  if (c == '\n') {
    if (rx.overflow) {
      sendError("Command too long");
    } else {
      rx.buf[rx.len] = '\0';
      char *s = rx.buf;
      while (*s == ' ' || *s == '\t') s++;
      size_t l = strlen(s);
      while (l > 0 && (s[l - 1] == ' ' || s[l - 1] == '\t')) s[--l] = '\0';
      if (l > 0) processCommand(s, fromNet);    // empty lines ignored
    }
    rx.len = 0;
    rx.overflow = false;
  } else if (c == '\r') {
    // ignore (CRLF line endings)
  } else if (rx.len < RX_BUF_SIZE - 1) {
    rx.buf[rx.len++] = c;
  } else {
    rx.overflow = true;
  }
}

static LineRx g_serialRx = {};

static void handleSerial() {
  uint32_t nowMs = millis();
  rxExpire(g_serialRx, nowMs);
  int budget = 64;                          // bound work per call
  while (budget-- > 0 && Serial.available() > 0)
    rxByte(g_serialRx, (char)Serial.read(), nowMs, false);
}

// Accepts the GUI connection and reads its commands. Runs in every state.
static void tcpService() {
  static uint32_t lastPollMs = 0;
  uint32_t nowMs = millis();
  if (!g_serverStarted || nowMs - lastPollMs < NET_POLL_MS) return;
  lastPollMs = nowMs;

  WiFiClient incoming = g_server.accept();
  if (incoming) {
    if (g_netActive) {
      incoming.stop();                      // only one controller at a time
    } else {
      g_client = incoming;
      g_client.setNoDelay(true);
      g_netActive = true;
      g_netLastRxMs = nowMs;
      sendEvent("LINK", "Wi-Fi client connected");
    }
  }
  if (!g_netActive) return;

  rxExpire(g_netRx, nowMs);
  int budget = 64;
  while (budget-- > 0 && g_netActive && g_client.available() > 0) {
    int c = g_client.read();
    if (c < 0) break;
    g_netLastRxMs = nowMs;
    rxByte(g_netRx, (char)c, nowMs, true);
  }
  if (!g_netActive) return;

  if (!g_client.connected() || nowMs - g_netLastRxMs > NET_IDLE_TIMEOUT_MS) {
    netDrop();
    return;
  }
  netFlush();
}

// Disarm if the Wi-Fi link that armed the system goes away.
static void linkFailsafe() {
  if (g_state != ST_ARMED || !g_armedByNet) return;
  if (g_netActive && millis() - g_netLastRxMs <= NET_ARM_TIMEOUT_MS) return;
  g_state = ST_READY;                       // servos hold last position
  pidReset(pidPitch);
  pidReset(pidRoll);
  sendEvent("LINK_LOST", "Wi-Fi control link lost, disarmed");
}

// =====================================================================
// WIFI + OTA
// Wi-Fi connects in the background and never blocks the control loop.
// OTA is serviced only while not ARMED / CALIBRATING, because an upload
// blocks loop() until it finishes.
// =====================================================================
static bool     g_otaStarted   = false;
static bool     g_wifiWasUp    = false;
static uint32_t g_lastOtaPollMs = 0;

static void wifiBegin() {
  WiFi.persistent(false);
  WiFi.setHostname(OTA_HOSTNAME);          // must precede mode()
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setSleep(false);                    // modem sleep adds large latency
}

static void otaSetup() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
  ArduinoOTA.onStart([]() {
    g_state = ST_UNCALIBRATED;             // disarmed; recalibrate afterwards
    pidReset(pidPitch);
    pidReset(pidRoll);
    sendEvent("OTA", "update started");
  });
  ArduinoOTA.onEnd([]() { sendEvent("OTA", "update complete, rebooting"); });
  ArduinoOTA.onError([](ota_error_t e) {
    char msg[40];
    snprintf(msg, sizeof(msg), "update failed, code %u", (unsigned)e);
    sendEvent("OTA", msg);
  });
}

static void networkService() {
  if (g_state == ST_ARMED || g_state == ST_CALIBRATING) return;

  uint32_t nowMs = millis();
  if (nowMs - g_lastOtaPollMs < OTA_POLL_MS) return;
  g_lastOtaPollMs = nowMs;

  bool up = (WiFi.status() == WL_CONNECTED);
  if (up && !g_wifiWasUp) {
    if (!g_otaStarted) {
      ArduinoOTA.begin();                   // also starts <hostname>.local
      g_otaStarted = true;
      g_server.begin();
      g_serverStarted = true;
    }
    char msg[80];
    snprintf(msg, sizeof(msg), "connected, IP %s", WiFi.localIP().toString().c_str());
    sendEvent("WIFI", msg);
  } else if (!up && g_wifiWasUp) {
    sendEvent("WIFI", "connection lost");
  }
  g_wifiWasUp = up;

  if (up && g_otaStarted) ArduinoOTA.handle();
}

// =====================================================================
// ARDUINO ENTRY POINTS
// =====================================================================
static uint32_t g_nextControlUs = 0;
static uint32_t g_nextTelemUs   = 0;

void setup() {
  // Needed on every core version: without a TX buffer, availableForWrite()
  // never exceeds the UART FIFO, so telemetry frames would always be skipped.
  Serial.setTxBufferSize(1024);             // must precede begin()
  Serial.begin(SERIAL_BAUD);

  servoAttach(PIN_SERVO_PITCH, CH_PITCH);
  servoAttach(PIN_SERVO_ROLL, CH_ROLL);
  servosInitNeutral();                      // only time neutral is commanded

  pidInit(pidPitch, KP_START, KI_START, KD_START);
  pidInit(pidRoll,  KP_START, KI_START, KD_START);

  // Never auto-arm, never auto-calibrate. Wait for GUI commands.
  g_state = mpuInit() ? ST_UNCALIBRATED : ST_FAULT;
  sendEvent("BOOT", g_state == ST_FAULT ? "MPU6050 init failed" : "send CALIBRATE");

  otaSetup();
  wifiBegin();                              // returns immediately

  uint32_t now = micros();
  g_lastStepUs    = now;
  g_nextControlUs = now + LOOP_PERIOD_US;
  g_nextTelemUs   = now + TELEMETRY_PERIOD_US;
}

void loop() {
  handleSerial();
  tcpService();
  linkFailsafe();
  networkService();

  uint32_t now = micros();
  if ((int32_t)(now - g_nextControlUs) >= 0) {
    g_nextControlUs += LOOP_PERIOD_US;
    if ((int32_t)(now - g_nextControlUs) >= 0) g_nextControlUs = now + LOOP_PERIOD_US;  // overrun: resync
    controlStep(now);
  } else if ((int32_t)(now - g_nextTelemUs) >= 0) {
    g_nextTelemUs = now + TELEMETRY_PERIOD_US;
    sendTelemetry();
  }
}