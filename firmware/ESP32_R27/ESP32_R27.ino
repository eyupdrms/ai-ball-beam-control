#include <Arduino.h>
#include "Controller.h"
#include <Wire.h>
#include <VL53L0X.h>
#include <driver/mcpwm_prelude.h>

#if CONFIG_IDF_TARGET_ESP32S3
constexpr int SDA_PIN = 8, SCL_PIN = 9, PWM_PIN = 18;
#elif CONFIG_IDF_TARGET_ESP32
constexpr int SDA_PIN = 21, SCL_PIN = 22, PWM_PIN = 18;
#else
#error "Select ESP32 or ESP32-S3; confirm the physical board pin mapping."
#endif

constexpr int DEFAULT_LOW_US = 1464, DEFAULT_NEUTRAL_US = 1470, DEFAULT_HIGH_US = 1480;
constexpr int PWM_PERIOD_US = 20000;
int lowUs = DEFAULT_LOW_US, neutralUs = DEFAULT_NEUTRAL_US, highUs = DEFAULT_HIGH_US;
constexpr uint32_t COMMAND_TIMEOUT_MS = 120, SAMPLE_TIMEOUT_MS = 75;
constexpr uint32_t NEUTRAL_HOLD_MS = 350;
VL53L0X sensor;
mcpwm_timer_handle_t timerHandle = nullptr;
mcpwm_cmpr_handle_t comparator = nullptr;
mcpwm_gen_handle_t generator = nullptr;
bool pwmReady = false, sensorReady = false, valid = false;
char state = 'O';  // O=off, A=armed, B=neutral hold, F=fault/off
const char* reason = "NONE";
uint32_t seq = 0, lastGood = 0, lastCommand = 0, lastAccepted = 0, brakeAt = 0;
int pulseUs = 0;
bool faulted = false;
bool autonomous = false;
R27::Controller controller;
uint32_t previousUs = 0;

bool setupPwm() {
  mcpwm_timer_config_t cfg = {};
  cfg.group_id = 0; cfg.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT;
  cfg.resolution_hz = 1000000; cfg.period_ticks = PWM_PERIOD_US;
  cfg.count_mode = MCPWM_TIMER_COUNT_MODE_UP;
  mcpwm_oper_handle_t oper = nullptr;
  mcpwm_operator_config_t op = {}; op.group_id = 0;
  mcpwm_comparator_config_t cmp = {}; cmp.flags.update_cmp_on_tez = true;
  mcpwm_generator_config_t gen = {}; gen.gen_gpio_num = PWM_PIN;
  return mcpwm_new_timer(&cfg, &timerHandle) == ESP_OK &&
      mcpwm_new_operator(&op, &oper) == ESP_OK &&
      mcpwm_operator_connect_timer(oper, timerHandle) == ESP_OK &&
      mcpwm_new_comparator(oper, &cmp, &comparator) == ESP_OK &&
      mcpwm_comparator_set_compare_value(comparator, DEFAULT_NEUTRAL_US) == ESP_OK &&
      mcpwm_new_generator(oper, &gen, &generator) == ESP_OK &&
      mcpwm_generator_set_force_level(generator, 0, true) == ESP_OK &&
      mcpwm_generator_set_action_on_timer_event(generator,
          MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)) == ESP_OK &&
      mcpwm_generator_set_action_on_compare_event(generator,
          MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comparator, MCPWM_GEN_ACTION_LOW)) == ESP_OK &&
      mcpwm_timer_enable(timerHandle) == ESP_OK &&
      mcpwm_timer_start_stop(timerHandle, MCPWM_TIMER_START_NO_STOP) == ESP_OK;
}

bool setPulse(int us) {
  if (!pwmReady || us < lowUs || us > highUs) return false;
  if (mcpwm_comparator_set_compare_value(comparator, us) != ESP_OK) return false;
  if (!pulseUs && mcpwm_generator_set_force_level(generator, -1, true) != ESP_OK) return false;
  pulseUs = us;
  return true;
}

void signalOff() {
  if (generator) mcpwm_generator_set_force_level(generator, 0, true);
  pulseUs = 0;
}

void stopMotion(const char* why, bool fault) {
  if (state != 'A') return;
  autonomous = false;
  reason = why; faulted = fault; brakeAt = millis();
  if (setPulse(neutralUs)) state = 'B';
  else { signalOff(); state = 'F'; reason = "PWM"; }
}

void watchdog() {
  uint32_t now = millis();
  if (state == 'A' && now-lastCommand >= COMMAND_TIMEOUT_MS) stopMotion("LINK", true);
  if (state == 'A' && now-lastGood >= SAMPLE_TIMEOUT_MS) stopMotion("SENSOR", true);
  if (state == 'B' && now-brakeAt >= NEUTRAL_HOLD_MS) {
    signalOff(); state = faulted ? 'F' : 'O';
  }
}

void command(char* line) {
  unsigned long s = 0;
  int us = 0, consumed = 0;
  if (!strcmp(line, "STOP")) { stopMotion("STOP", false); return; }
  if (!strcmp(line, "RESET") && state == 'F' && pwmReady && sensorReady) {
    state = 'O'; reason = "NONE"; faulted = false; return;
  }
  if (!strcmp(line, "PARK") && autonomous && state == 'A') {
    if (!valid || !setPulse(R27::neutral)) { stopMotion("PWM", true); return; }
    autonomous = false;
    reason = "PARK";
    lastCommand = millis();
    lastAccepted = seq;
    return;
  }
  if (!strcmp(line, "LOCAL")) {
    if ((state == 'O' || (state == 'A' && !strcmp(reason, "PARK"))) && valid && millis()-lastGood < SAMPLE_TIMEOUT_MS) {
      lowUs = R27::low; highUs = R27::high; neutralUs = R27::neutral;
      if (setPulse(neutralUs)) {
        autonomous = true; state = 'A'; reason = "LOCAL";
        previousUs = 0; lastCommand = millis();
      }
    }
    return;
  }
  if (autonomous) return;
  // Read-only inference check, never arms PWM.
  if (state == 'O' && !pulseUs && !strncmp(line, "M,", 2)) {
    double e, v, j;
    if (sscanf(line, "M,%lf,%lf,%lf%n", &e, &v, &j, &consumed) == 3 &&
        !line[consumed] && std::isfinite(e) && std::isfinite(v) && std::isfinite(j)) {
      const double y = R27::predict(e, v, j);
      if (std::isfinite(y)) Serial.printf("M,%.12f,%d\n", y, R27::decision(y));
    }
    return;
  }
  int low = DEFAULT_LOW_US, neutral = DEFAULT_NEUTRAL_US, high = DEFAULT_HIGH_US;
  int fields = sscanf(line, "ARM,%lu,%d,%d,%d%n", &s, &low, &neutral, &high, &consumed);
  bool arm = fields == 4 && !line[consumed];
  if (!arm) {
    consumed = 0;
    arm = sscanf(line, "ARM,%lu%n", &s, &consumed) == 1 && !line[consumed];
    low = DEFAULT_LOW_US; neutral = DEFAULT_NEUTRAL_US; high = DEFAULT_HIGH_US;
  }
  if (arm) {
    if (state == 'O' && valid && s == seq && millis()-lastGood < SAMPLE_TIMEOUT_MS &&
        0 < low && low < neutral && neutral < high && high < PWM_PERIOD_US) {
      lowUs = low; neutralUs = neutral; highUs = high;
      if (setPulse(neutralUs)) {
        state = 'A'; reason = "NONE"; lastCommand = millis(); lastAccepted = seq;
      }
    }
    return;
  }
  consumed = 0;
  if (sscanf(line, "U,%lu,%d%n", &s, &us, &consumed) == 2 && !line[consumed]) {
    if (state != 'A') return;
    // Ignore a delayed or duplicated serial frame. It cannot renew the watchdog.
    if (s != seq || s == lastAccepted) return;
    if (!strcmp(reason, "PARK") && us != R27::neutral) { stopMotion("BAD_COMMAND", true); return; }
    if (!valid || !setPulse(us)) { stopMotion("BAD_COMMAND", true); return; }
    lastAccepted = seq; lastCommand = millis(); return;
  }
  stopMotion("BAD_COMMAND", true);
}

void service() {
  static char line[96]; static size_t n = 0; static bool bad = false;
  watchdog();
  for (int i=0; i<96 && Serial.available(); i++) {
    char ch = Serial.read();
    if (ch == '\n') {
      line[n] = 0;
      if (bad) stopMotion("BAD_COMMAND", true);
      else if (n) command(line);
      n = 0; bad = false;
    } else if (ch != '\r') {
      if (ch < 32 || ch > 126 || n >= sizeof(line)-1) bad = true;
      else line[n++] = ch;
    }
  }
}

bool readBytes(uint8_t reg, uint8_t* data, uint8_t count) {
  Wire.beginTransmission(0x29); Wire.write(reg);
  if (Wire.endTransmission() != 0 || Wire.requestFrom(0x29, count) != count) return false;
  for (int i=0; i<count; i++) data[i] = Wire.read();
  return true;
}

bool readSample(uint16_t& raw, uint8_t& status) {
  uint32_t start = millis(); uint8_t flags = 0;
  do {
    service();
    if (!readBytes(VL53L0X::RESULT_INTERRUPT_STATUS, &flags, 1)) return false;
    if (flags & 7) break;
    delay(1);
  } while (millis()-start < 60);
  if (!(flags & 7)) return false;
  uint8_t data[12];
  if (!readBytes(VL53L0X::RESULT_RANGE_STATUS, data, 12)) return false;
  raw = (uint16_t(data[10]) << 8) | data[11]; status = (data[0] & 0x78) >> 3;
  sensor.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 1);
  return !sensor.last_status && status == 11 && raw > 0 && raw < 8190;
}

void setup() {
  pinMode(PWM_PIN, OUTPUT); digitalWrite(PWM_PIN, LOW);
  Serial.begin(115200);
  pwmReady = setupPwm();
  Wire.begin(SDA_PIN, SCL_PIN, 100000); Wire.setTimeOut(5);
  sensor.setTimeout(55);
  uint8_t id = 0;
  sensorReady = readBytes(0xc0, &id, 1) && id == 0xee && sensor.init() && sensor.setMeasurementTimingBudget(30000);
  if (sensorReady) { sensor.startContinuous(35); sensorReady = !sensor.last_status; }
  if (!pwmReady || !sensorReady) { state = 'F'; reason = pwmReady ? "INIT_SENSOR" : "INIT_PWM"; }
}

void loop() {
  service();
  uint16_t raw = 0; uint8_t status = 0;
  valid = sensorReady && readSample(raw, status);
  if (valid) lastGood = millis();
  else stopMotion("SENSOR", true);
  if (autonomous && state == 'A' && valid) {
    uint32_t now = micros();
    if (!previousUs) controller.reset(raw);
    const double dt = previousUs ? (now-previousUs)*1e-6 : .034;
    previousUs = now;
    int pulse = controller.step(raw,dt);
    if (!setPulse(pulse)) stopMotion("BAD_COMMAND",true);
    else lastCommand = millis();
  }
  ++seq;
  // Never wait for a disconnected USB receiver. Watchdog keeps executing.
  char out[96];
  int n = snprintf(out, sizeof(out), "S,%lu,%lu,%u,%u,%u,%d,%c,%s\n",
      (unsigned long)seq, (unsigned long)micros(), raw, status, valid ? 1 : 0, pulseUs, state, reason);
  if (n > 0 && n < int(sizeof(out)) && Serial.availableForWrite() >= n) Serial.write((uint8_t*)out, n);
  if (!valid) delay(5);
  if (!sensorReady) delay(30);
}
