// =====================================================================
// TVC bench sketch (ESP32) - UNLOADED BENCH TESTING ONLY
// MPU6050 -> complementary filter -> PID -> 2 gimbal servos
//
// Power up and hold the MPU6050 still for about 2 s. The orientation it
// has then becomes pitch = 0, roll = 0, and the servos start following.
// There is no arming step: the servos are live as soon as zeroing ends.
//
// Telemetry: one JSON line at 20 Hz on USB serial and on TCP port 3333.
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <lwip/sockets.h>
#include <math.h>
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <driver/mcpwm_prelude.h>
#endif

// ------------------------------ SETTINGS -----------------------------
// Wi-Fi (2.4 GHz). Do not push real passwords to a public repository.
const char *WIFI_SSID     = "dogra";
const char *WIFI_PASSWORD = "nomnom123";
const char *HOSTNAME      = "tvc-esp32";
const char *OTA_PASSWORD  = "tvc-ota-123";

// PID gains (output = torque in N*m, angle in deg, rate in deg/s)
const float KP = 0.35f;
const float KI = 0.0f;
const float KD = 0.03f;

// Pins
const int PIN_SDA         = 21;
const int PIN_SCL         = 23;
const int PIN_SERVO_PITCH = 19;
const int PIN_SERVO_ROLL  = 18;

// Gimbal and servos
const float GIMBAL_LIMIT_DEG = 23.3f;    // max gimbal deflection
const float SERVO_PER_GIMBAL = 3.0f;    // servo deg per gimbal deg
const float PITCH_SERVO_DIR  = +1.0f;   // use -1 if it moves the wrong way
const float ROLL_SERVO_DIR   = +1.0f;   // use -1 if it moves the wrong way

// Vehicle model (PLACEHOLDERS, not measured)
const float ARM_LENGTH_M = 0.30f;       // CG to gimbal pivot
const float THRUST_NEWTON = 15.0f;

// Loop and filter
const uint32_t CONTROL_PERIOD_US   = 5000;   // 200 Hz
const uint32_t TELEMETRY_PERIOD_MS = 50;     // 20 Hz
const float    COMP_ALPHA          = 0.98f;  // gyro weight in the filter
const float    INTEGRAL_LIMIT      = 20.0f;  // deg*s
const int      ZERO_SAMPLES        = 400;    // 2 s
const float    ZERO_MAX_GYRO_SPREAD = 3.0f;  // deg/s, more than this = moving

const uint8_t MPU_ADDR = 0x68;
const float   RAD2DEG_F = 57.2957795f;

// ------------------------------- STATE -------------------------------
bool  zeroed   = false;
int   failures = 0;                       // consecutive IMU read failures

float pitch = 0, roll = 0;                // deg
float pitchRate = 0, rollRate = 0;        // deg/s
float pitchIntegral = 0, rollIntegral = 0;
float pitchTorque = 0, rollTorque = 0;    // PID outputs, N*m
float servoPitch = 90, servoRoll = 90;    // commanded servo angle, deg

// Found during zeroing
float gyroBias[3];
float level[3][3];                        // rotates boot "up" onto +Z
float flip = 1;                           // -1 if the sensor boots upside down

// Running totals used while zeroing
int   zeroCount = 0;
float accSum[3], gyrSum[3], gyrMin[3], gyrMax[3];

WiFiServer server(3333);
WiFiClient client;
bool networkStarted = false;

// ------------------------------- SERVOS ------------------------------
// Core 3.x uses MCPWM because LEDC writes can stall the loop there.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
mcpwm_cmpr_handle_t servoCmp[2];

void servoSetup() {
  mcpwm_timer_handle_t timer = nullptr;
  mcpwm_timer_config_t tc = {};
  tc.clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT;
  tc.resolution_hz = 1000000;                      // 1 tick = 1 us
  tc.count_mode    = MCPWM_TIMER_COUNT_MODE_UP;
  tc.period_ticks  = 20000;                        // 50 Hz
  ESP_ERROR_CHECK(mcpwm_new_timer(&tc, &timer));

  const int pins[2] = {PIN_SERVO_PITCH, PIN_SERVO_ROLL};
  for (int i = 0; i < 2; i++) {
    mcpwm_oper_handle_t oper = nullptr;
    mcpwm_operator_config_t oc = {};
    ESP_ERROR_CHECK(mcpwm_new_operator(&oc, &oper));
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));

    mcpwm_comparator_config_t cc = {};
    cc.flags.update_cmp_on_tez = true;
    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &cc, &servoCmp[i]));
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(servoCmp[i], 1500));

    mcpwm_gen_handle_t gen = nullptr;
    mcpwm_generator_config_t gc = {};
    gc.gen_gpio_num = pins[i];
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &gc, &gen));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                     MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                       servoCmp[i], MCPWM_GEN_ACTION_LOW)));
  }
  ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
  ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
}

void servoPulse(int channel, float us) {
  mcpwm_comparator_set_compare_value(servoCmp[channel], (uint32_t)us);
}
#else
void servoSetup() {
  ledcSetup(0, 50, 14);
  ledcSetup(1, 50, 14);
  ledcAttachPin(PIN_SERVO_PITCH, 0);
  ledcAttachPin(PIN_SERVO_ROLL, 1);
  ledcWrite(0, 1500 * 16383 / 20000);
  ledcWrite(1, 1500 * 16383 / 20000);
}

void servoPulse(int channel, float us) {
  ledcWrite(channel, (uint32_t)(us * 16383.0f / 20000.0f));
}
#endif

// 0..180 deg maps to 1000..2000 us
void servoWrite(int channel, float deg) {
  servoPulse(channel, 1000.0f + deg * 1000.0f / 180.0f);
}

// ------------------------------ MPU6050 ------------------------------
bool mpuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

void mpuSetup() {
  mpuWrite(0x6B, 0x00);   // wake up
  delay(100);
  mpuWrite(0x1A, 0x03);   // low-pass filter, about 42 Hz
  mpuWrite(0x1B, 0x08);   // gyro  +-500 deg/s
  mpuWrite(0x1C, 0x00);   // accel +-2 g
}

// acc in g, gyr in deg/s, both in the sensor's own axes
bool mpuRead(float acc[3], float gyr[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 14) != 14) return false;

  int16_t raw[7];                         // ax ay az temp gx gy gz
  bool allZero = true;
  for (int i = 0; i < 7; i++) {
    int high = Wire.read();
    int low  = Wire.read();
    raw[i] = (int16_t)((high << 8) | low);
    if (raw[i] != 0) allZero = false;
  }
  if (allZero) return false;              // sensor asleep or bus dead

  for (int i = 0; i < 3; i++) {
    acc[i] = raw[i] / 16384.0f;
    gyr[i] = raw[i + 4] / 65.5f;
  }
  return true;
}

// ------------------------------ ZEROING ------------------------------
// Build the rotation that turns the measured "up" direction into +Z, so
// the sensor can be mounted in any orientation.
void setLevelFrame(float ux, float uy, float uz) {
  flip = (uz < 0) ? -1.0f : 1.0f;         // upside down: turn 180 deg about X first
  uy *= flip;
  uz *= flip;

  float vx = uy, vy = -ux;
  float k = 1.0f / (1.0f + uz);
  float m[3][3] = {
    {1 - k * vy * vy, k * vx * vy,     vy},
    {k * vx * vy,     1 - k * vx * vx, -vx},
    {-vy,             vx,              1 - k * (vx * vx + vy * vy)}
  };
  memcpy(level, m, sizeof(level));
}

// Rotates a sensor vector into the boot-level frame (in place).
void toLevelFrame(float v[3]) {
  float s[3] = {v[0], v[1] * flip, v[2] * flip};
  for (int i = 0; i < 3; i++)
    v[i] = level[i][0] * s[0] + level[i][1] * s[1] + level[i][2] * s[2];
}

// Collects samples until the sensor has been still for ZERO_SAMPLES.
void zeroStep(const float acc[3], const float gyr[3]) {
  for (int i = 0; i < 3; i++) {
    if (zeroCount == 0) {
      accSum[i] = gyrSum[i] = 0;
      gyrMin[i] = gyrMax[i] = gyr[i];
    }
    accSum[i] += acc[i];
    gyrSum[i] += gyr[i];
    gyrMin[i] = fminf(gyrMin[i], gyr[i]);
    gyrMax[i] = fmaxf(gyrMax[i], gyr[i]);
    if (gyrMax[i] - gyrMin[i] > ZERO_MAX_GYRO_SPREAD) {
      zeroCount = 0;                      // moved: start again
      return;
    }
  }
  if (++zeroCount < ZERO_SAMPLES) return;

  float up[3];
  for (int i = 0; i < 3; i++) {
    gyroBias[i] = gyrSum[i] / ZERO_SAMPLES;
    up[i] = accSum[i] / ZERO_SAMPLES;
  }
  float mag = sqrtf(up[0] * up[0] + up[1] * up[1] + up[2] * up[2]);
  if (mag < 0.5f) {                       // no sensible gravity reading
    zeroCount = 0;
    return;
  }
  setLevelFrame(up[0] / mag, up[1] / mag, up[2] / mag);
  zeroed = true;
}

// ------------------------------ CONTROL ------------------------------
float pidTorque(float angle, float rate, float &integral, float dt) {
  float error = 0.0f - angle;             // target is the boot orientation
  integral = constrain(integral + error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
  return KP * error + KI * integral - KD * rate;
}

// Torque -> gimbal angle, using torque = thrust * arm * sin(angle)
float gimbalAngle(float torque) {
  float ratio = constrain(-torque / (THRUST_NEWTON * ARM_LENGTH_M), -1.0f, 1.0f);
  return constrain(asinf(ratio) * RAD2DEG_F, -GIMBAL_LIMIT_DEG, GIMBAL_LIMIT_DEG);
}

void controlStep(float dt) {
  float acc[3], gyr[3];
  if (!mpuRead(acc, gyr)) {               // servos hold their last position
    zeroCount = 0;
    if (++failures % 200 == 0) mpuSetup();
    return;
  }
  failures = 0;

  if (!zeroed) {
    zeroStep(acc, gyr);
    return;
  }

  for (int i = 0; i < 3; i++) gyr[i] -= gyroBias[i];
  toLevelFrame(acc);
  toLevelFrame(gyr);

  // Complementary filter: roll is about X, pitch is about Y
  rollRate  = gyr[0];
  pitchRate = gyr[1];
  roll  += rollRate * dt;
  pitch += pitchRate * dt;

  float mag = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (mag > 0.8f && mag < 1.2f) {         // trust accel only near 1 g
    float accRoll  = atan2f(acc[1], acc[2]) * RAD2DEG_F;
    float accPitch = atan2f(-acc[0], sqrtf(acc[1] * acc[1] + acc[2] * acc[2])) * RAD2DEG_F;
    roll  = COMP_ALPHA * roll  + (1 - COMP_ALPHA) * accRoll;
    pitch = COMP_ALPHA * pitch + (1 - COMP_ALPHA) * accPitch;
  }

  pitchTorque = pidTorque(pitch, pitchRate, pitchIntegral, dt);
  rollTorque  = pidTorque(roll,  rollRate,  rollIntegral,  dt);

  servoPitch = 90 + PITCH_SERVO_DIR * SERVO_PER_GIMBAL * gimbalAngle(pitchTorque);
  servoRoll  = 90 + ROLL_SERVO_DIR  * SERVO_PER_GIMBAL * gimbalAngle(rollTorque);
  servoWrite(0, servoPitch);
  servoWrite(1, servoRoll);
}

// ------------------------------ NETWORK ------------------------------
void networkStep() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!networkStarted) {
    ArduinoOTA.begin();                   // also provides tvc-esp32.local
    server.begin();
    networkStarted = true;
  }
  ArduinoOTA.handle();                    // an upload pauses control until done

  WiFiClient incoming = server.accept();
  if (incoming) {                         // the newest connection wins
    client.stop();
    client = incoming;
  }
}

void sendTelemetry() {
  const char *state = failures > 20 ? "SENSOR ERROR" : (zeroed ? "RUNNING" : "ZEROING");

  char line[320];
  int n = snprintf(line, sizeof(line),
      "{\"state\":\"%s\",\"ip\":\"%s\",\"pitch\":%.2f,\"roll\":%.2f,"
      "\"pitch_rate\":%.2f,\"roll_rate\":%.2f,\"servo_pitch\":%.2f,"
      "\"servo_roll\":%.2f,\"tau_p\":%.4f,\"tau_r\":%.4f}\n",
      state, WiFi.localIP().toString().c_str(), pitch, roll,
      pitchRate, rollRate, servoPitch, servoRoll, pitchTorque, rollTorque);
  if (n <= 0 || n >= (int)sizeof(line)) return;

  // Neither send may block the control loop.
  if (Serial.availableForWrite() >= n) Serial.write((const uint8_t *)line, n);
  if (client.fd() >= 0) lwip_send(client.fd(), line, n, MSG_DONTWAIT);
}

// ------------------------------ ARDUINO ------------------------------
void setup() {
  Serial.setTxBufferSize(1024);           // must come before begin()
  Serial.begin(115200);

  servoSetup();                           // servos start centred

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  Wire.setTimeOut(5);
  mpuSetup();

  WiFi.setHostname(HOSTNAME);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);   // connects in the background
  WiFi.setSleep(false);
  ArduinoOTA.setHostname(HOSTNAME);
  ArduinoOTA.setPassword(OTA_PASSWORD);
}

void loop() {
  static uint32_t lastControlUs = 0;
  static uint32_t lastTelemetryMs = 0;

  uint32_t nowUs = micros();
  if (nowUs - lastControlUs >= CONTROL_PERIOD_US) {
    float dt = min((nowUs - lastControlUs) * 1e-6f, 0.02f);
    lastControlUs = nowUs;
    controlStep(dt);
  }

  if (millis() - lastTelemetryMs >= TELEMETRY_PERIOD_MS) {
    lastTelemetryMs = millis();
    networkStep();
    sendTelemetry();
  }
}