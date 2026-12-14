/*
  Solar Panel Cleaning Robot - ESP32-S3 (Precision Autopilot + Teach & Repeat v3.0)
  Shared Arduino-free control_core + params.json/config.h single source of truth.
  Preserves all 11 original HTTP endpoints, GPIO pin map, SURFACE_GUARD/WALL_GUARD,
  0 ms pre-brake, multi-ping confirmation, and 9-lane Canadian Solar 610W preset,
  while adding:
    - Self-arming Manual-Mode Active Hazard Guard with automatic safe reverse retreat
    - NVS-persisted Teach & Repeat (Record & Replay) queue via /teach
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include "config.h"
#include "control_core.h"
#include "page.h"

// ---------------- PINS (from params.json -> config.h) ----------------
#define PIN_ENA        SC_PINS_ENA
#define PIN_IN1        SC_PINS_IN1
#define PIN_IN2        SC_PINS_IN2
#define PIN_IN3        SC_PINS_IN3
#define PIN_IN4        SC_PINS_IN4
#define PIN_ENB        SC_PINS_ENB
#define PIN_ROLLER_IN1 SC_PINS_ROLLER_IN1
#define PIN_ROLLER_IN2 SC_PINS_ROLLER_IN2
#define PIN_TRIG_F     SC_PINS_TRIG_F
#define PIN_ECHO_F     SC_PINS_ECHO_F
#define PIN_TRIG_L     SC_PINS_TRIG_L
#define PIN_ECHO_L     SC_PINS_ECHO_L
#define PIN_VBAT_ADC   SC_PINS_VBAT_ADC

// ---------------- STATE ----------------
WebServer   server(80);
Preferences teachPrefs;
ScCore      core;
ScOutput    lastOut;

int           rollerHoldPct    = 0;
unsigned long rollerHoldStart  = 0;
bool          rollerHoldActive = false;
bool          rollerHoldExpect = false;
unsigned long rollerKickStart  = 0;
bool          rollerKicking    = false;
int           lastRollerPwm    = 0;

int           joyX = 0, joyY = 0;
unsigned long lastJoyMs = 0;
bool          joyFresh  = false;

int           testL = 0, testR = 0;
unsigned long testStartMs = 0;
bool          testActive  = false;

// Raw & median-filtered ultrasonic readings (999 = open air / no echo)
int           rawF  = 999, rawL  = 999;
int           distF = 999, distL = 999;
int           histF[3] = {999, 999, 999};
int           histL[3] = {999, 999, 999};
unsigned long frontReadCount = 0;
unsigned long leftReadCount  = 0;
unsigned long lastCtrlMs     = 0;

// ---------------- NVS PERSISTENCE FOR TEACH & REPEAT QUEUE ----------------
static const uint32_t TEACH_NVS_MAGIC = 0x53435433UL; // "SCT3"

void saveTeachToNvs() {
  int32_t n = sc_core_teach_count(&core);
  if (!teachPrefs.begin("sc_teach", false)) return;
  if (n <= 0 || n > SC_TEACH_MAX_SEGMENTS) {
    teachPrefs.clear();
    teachPrefs.end();
    return;
  }
  teachPrefs.putUInt("magic", TEACH_NVS_MAGIC);
  teachPrefs.putInt("count", n);
  teachPrefs.putBytes("segs", core.teach_segs, (size_t)n * sizeof(ScTeachSeg));
  teachPrefs.end();
}

void loadTeachFromNvs() {
  if (!teachPrefs.begin("sc_teach", true)) return;
  uint32_t magic = teachPrefs.getUInt("magic", 0);
  int32_t n = teachPrefs.getInt("count", 0);
  if (magic == TEACH_NVS_MAGIC && n > 0 && n <= SC_TEACH_MAX_SEGMENTS) {
    ScTeachSeg buf[SC_TEACH_MAX_SEGMENTS];
    size_t expected = (size_t)n * sizeof(ScTeachSeg);
    if (teachPrefs.getBytesLength("segs") == expected) {
      teachPrefs.getBytes("segs", buf, expected);
      sc_core_teach_load_segs(&core, buf, n);
      Serial.printf("Loaded %d taught path segments from NVS.\n", (int)n);
    }
  }
  teachPrefs.end();
}

void clearTeachNvs() {
  if (!teachPrefs.begin("sc_teach", false)) return;
  teachPrefs.clear();
  teachPrefs.end();
}

// ---------------- MOTORS ----------------
void setSide(int in1, int in2, int pwmPin, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -SC_MOTOR_MAX_PWM, SC_MOTOR_MAX_PWM);
  if (speed > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (speed < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                { digitalWrite(in1, LOW);  digitalWrite(in2, LOW); }
  ledcWrite(pwmPin, abs(speed));
}

void brakeSide(int in1, int in2, int pwmPin) {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, HIGH);
  ledcWrite(pwmPin, SC_MOTOR_MAX_PWM);
}

void drive(int left, int right) {
  setSide(PIN_IN1, PIN_IN2, PIN_ENA, left,  SC_MOTOR_LEFT_INVERT != 0);
  setSide(PIN_IN3, PIN_IN4, PIN_ENB, right, SC_MOTOR_RIGHT_INVERT != 0);
}

void brakeMotors() {
  brakeSide(PIN_IN1, PIN_IN2, PIN_ENA);
  brakeSide(PIN_IN3, PIN_IN4, PIN_ENB);
}

void stopMotors() { drive(0, 0); }

int readVbatMv() {
  if (PIN_VBAT_ADC < 0) return 0; // no ADC divider wired on prototype
  int raw = analogRead(PIN_VBAT_ADC);
  // 12-bit ADC (0..4095) with 3.3V ref and 3:1 resistor divider -> mV
  return (int)((long)raw * 9900L / 4095L);
}

void applyRoller() {
  digitalWrite(PIN_ROLLER_IN2, LOW);
  unsigned long now = millis();
  if (rollerHoldActive && (now - rollerHoldStart > (unsigned long)SC_TIMING_RHOLD_TIMEOUT_MS)) {
    rollerHoldActive = false;
    rollerHoldPct = 0;
  }

  bool inCal = (core.mode == SC_MODE_AUTO && core.phase == SC_PHASE_CAL) ||
               (core.mode == SC_MODE_REPLAY && core.rep_sub == SC_REP_CAL);
  int pct = 0;
  if (core.mode != SC_MODE_FAULT && !inCal) {
    if (rollerHoldActive && rollerHoldPct > 0) pct = rollerHoldPct;
    else if (core.roller_on)                   pct = core.cfg.roller_pct;
  }

  int pwm = sc_pct_to_roller(pct);
  if (pwm > 0 && lastRollerPwm == 0) {
    rollerKicking = true;
    rollerKickStart = now;
  }
  if (pwm == 0 || (rollerKicking && (now - rollerKickStart >= (unsigned long)SC_MOTOR_ROLLER_KICK_MS))) {
    rollerKicking = false;
  }
  lastRollerPwm = pwm;
  ledcWrite(PIN_ROLLER_IN1, (pwm > 0 && rollerKicking) ? SC_MOTOR_ROLLER_MAX : pwm);
}

// ---------------- SENSORS ----------------
int readCmRaw(int trig, int echo) {
  if (digitalRead(echo) == HIGH) return 999;

  digitalWrite(trig, LOW);  delayMicroseconds(3);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long d = pulseIn(echo, HIGH, 6500);
  if (d == 0) return 999;
  int cm = (int)((d + 29) / 58);
  return (cm < 1) ? 1 : cm;
}

bool updateSensors() {
  static unsigned long lastSensorMs = 0;
  static bool readFrontNext = true;
  unsigned long now = millis();
  if (now - lastSensorMs < (unsigned long)SC_TIMING_SENSOR_INTERVAL_MS) return false;
  lastSensorMs = now;

  bool doFront = core.urgent_front_confirm ? true : readFrontNext;
  if (core.urgent_front_confirm) {
    core.urgent_front_confirm = 0;
    readFrontNext = false;
  } else {
    readFrontNext = !readFrontNext;
  }

  if (doFront) {
    rawF = readCmRaw(PIN_TRIG_F, PIN_ECHO_F);
    histF[0] = histF[1]; histF[1] = histF[2]; histF[2] = rawF;
    distF = sc_median3(histF[0], histF[1], histF[2]);
    frontReadCount++;
    return true; // new front ping -> allow 0 ms hazard pre-brake check
  } else {
    rawL = readCmRaw(PIN_TRIG_L, PIN_ECHO_L);
    histL[0] = histL[1]; histL[1] = histL[2]; histL[2] = rawL;
    distL = sc_median3(histL[0], histL[1], histL[2]);
    leftReadCount++;
    return false;
  }
}

void resetSensorHistories() {
  rawF = rawL = distF = distL = 999;
  for (int i = 0; i < 3; i++) { histF[i] = 999; histL[i] = 999; }
}

void testUltrasonic() {
  Serial.println("=== Ultrasonic Self-Test ===");
  for (int i = 0; i < 5; i++) {
    int f = readCmRaw(PIN_TRIG_F, PIN_ECHO_F);
    delay(60);
    int l = readCmRaw(PIN_TRIG_L, PIN_ECHO_L);
    delay(60);
    Serial.printf("Front: %d cm   Left: %d cm\n", f, l);
  }
}

// ---------------- CONTROL TICK (20 ms + 0 ms Front Hazard) ----------------
void runControlTick(unsigned long now) {
  ScInput in;
  in.now_ms           = (uint32_t)now;
  in.raw_f            = rawF;
  in.dist_f           = distF;
  in.front_read_count = (uint32_t)frontReadCount;
  in.raw_l            = rawL;
  in.dist_l           = distL;
  in.left_read_count  = (uint32_t)leftReadCount;
  in.joy_x            = joyX;
  in.joy_y            = joyY;
  in.last_joy_ms      = (uint32_t)lastJoyMs;
  in.joy_fresh        = joyFresh ? 1 : 0;
  in.vbat_mv          = readVbatMv();
  in.rhold_active     = rollerHoldActive ? 1 : 0;
  in.rhold_last_ms    = (uint32_t)rollerHoldStart;
  in.rhold_expect     = rollerHoldExpect ? 1 : 0;
  in.measured_v_mps   = 0.0f;

  sc_core_step(&core, &in, &lastOut);

  if (testActive && core.mode == SC_MODE_MANUAL && !core.manual_retreat_active) {
    if (now - testStartMs < (unsigned long)SC_TIMING_TEST_DURATION_MS) {
      drive(testL, testR);
      return;
    }
    testActive = false;
    stopMotors();
  }

  if (lastOut.brake_l || lastOut.brake_r) {
    brakeMotors();
  } else {
    drive(lastOut.pwm_l, lastOut.pwm_r);
  }
}

// ---------------- WEB (ALL 11 ENDPOINTS PRESERVED + /teach v3.0) ----------------
void setupWeb() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP("SolarBot", "12345678");

  server.on("/", []() { server.send_P(200, "text/html", PAGE); });

  // Joystick works in MANUAL (with active hazard guard/auto-retreat) and triggers PAUSE-AND-OVERRIDE during AUTO/REPLAY
  server.on("/drive", []() {
    joyX = constrain(server.arg("x").toInt(), -100, 100);
    joyY = constrain(server.arg("y").toInt(), -100, 100);
    lastJoyMs = millis();
    joyFresh = true;
    testActive = false;
    server.send(200, "text/plain", "ok");
  });

  server.on("/speed", []() {
    if (server.hasArg("d")) {
      int d = constrain(server.arg("d").toInt(), 0, 100);
      core.cfg.drive_pct = d;
      if (d > 0) sc_core_set_speed_pct(&core, d);
    }
    if (server.hasArg("a")) sc_core_set_speed_pct(&core, server.arg("a").toInt());
    if (server.hasArg("r")) core.cfg.roller_pct = constrain(server.arg("r").toInt(), 0, 100);
    server.send(200, "text/plain", "ok");
  });

  server.on("/roller", []() {
    bool inCal = (core.mode == SC_MODE_AUTO && core.phase == SC_PHASE_CAL) ||
                 (core.mode == SC_MODE_REPLAY && core.rep_sub == SC_REP_CAL);
    if (core.mode != SC_MODE_FAULT && !inCal) {
      core.roller_on = (server.arg("on").toInt() == 1) ? 1 : 0;
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/rhold", []() {
    int p = constrain(server.arg("p").toInt(), 0, 100);
    rollerHoldPct    = p;
    rollerHoldActive = (p > 0);
    rollerHoldExpect = (p > 0);
    rollerHoldStart  = millis();
    server.send(200, "text/plain", "ok");
  });

  server.on("/auto", []() {
    unsigned long now = millis();
    bool reqResume = server.hasArg("resume") || (server.arg("cmd") == "resume");
    if (reqResume || core.mode == SC_MODE_FAULT || core.mode == SC_MODE_OVERRIDE) {
      bool ok = sc_core_resume(&core, (uint32_t)now, (uint32_t)frontReadCount, (uint32_t)leftReadCount) != 0;
      server.send(200, "text/plain", ok ? "resumed" : "blocked");
      return;
    }
    if (core.mode != SC_MODE_AUTO) {
      bool wasRec = (core.teach_recording != 0);
      if (!core.cal_valid) resetSensorHistories();
      joyX = joyY = 0; joyFresh = false;
      testActive = false;
      sc_core_start_auto(&core, (uint32_t)now, (uint32_t)frontReadCount, (uint32_t)leftReadCount);
      if (wasRec) saveTeachToNvs();
    }
    server.send(200, "text/plain", core.edge_armed ? "edge" : "calibrating");
  });

  server.on("/autocfg", []() {
    if (server.hasArg("preset")) {
      String p = server.arg("preset");
      if (p == "bench") sc_config_preset_bench(&core.cfg);
      else if (p == "610w") sc_config_preset_610w(&core.cfg);
    }
    if (server.hasArg("turn"))  core.cfg.turn90_ms   = constrain(server.arg("turn").toInt(),  200, 2500);
    if (server.hasArg("shift")) core.cfg.shift_ms    = constrain(server.arg("shift").toInt(), 200, 3000);
    if (server.hasArg("back"))  core.cfg.back_ms     = constrain(server.arg("back").toInt(),  200, 2500);
    if (server.hasArg("fwd"))   core.cfg.max_fwd_ms  = constrain(server.arg("fwd").toInt(),  1000, 35000);
    if (server.hasArg("lanes")) core.cfg.total_lanes = constrain(server.arg("lanes").toInt(),   1, 16);
    if (server.hasArg("spd")) {
      int sp = constrain(server.arg("spd").toInt(), 10, 100);
      sc_core_set_speed_pct(&core, sp);
      core.cfg.drive_pct = sp;
    }
    if (server.hasArg("tspd"))  sc_core_set_turn_pct(&core, server.arg("tspd").toInt());
    if (server.hasArg("step"))  core.cfg.lane_step_m = constrain(server.arg("step").toInt(), 50, 250) * 0.001f;
    if (server.hasArg("tilt"))  core.cfg.tilt_deg    = constrain(server.arg("tilt").toFloat(), 0.0f, 35.0f);
    if (server.hasArg("mu"))    core.cfg.mu_est      = constrain(server.arg("mu").toFloat(),   0.35f, 1.0f);
    if (server.hasArg("recal")) sc_core_invalidate_cal(&core);
    server.send(200, "text/plain", "ok");
  });

  // v3.0 Teach & Repeat (Record & Replay) Endpoint
  server.on("/teach", []() {
    unsigned long now = millis();
    if (server.hasArg("cmd")) {
      String cmd = server.arg("cmd");
      if (cmd == "rec_start") {
        joyX = joyY = 0; joyFresh = false; testActive = false;
        bool ok = sc_core_teach_start_record(&core, (uint32_t)now) != 0;
        server.send(200, "text/plain", ok ? "recording" : "fault_blocked");
        return;
      }
      if (cmd == "rec_stop") {
        int32_t cnt = sc_core_teach_stop_record(&core, (uint32_t)now);
        saveTeachToNvs();
        server.send(200, "text/plain", "saved:" + String(cnt));
        return;
      }
      if (cmd == "play") {
        bool wasRec = (core.teach_recording != 0);
        if (wasRec) {
          sc_core_teach_stop_record(&core, (uint32_t)now);
          saveTeachToNvs();
        }
        uint8_t loopFlag = (server.arg("loop").toInt() == 1) ? 1 : 0;
        joyX = joyY = 0; joyFresh = false; testActive = false;
        bool ok = sc_core_teach_start_replay(&core, (uint32_t)now,
                                             (uint32_t)frontReadCount, (uint32_t)leftReadCount,
                                             loopFlag) != 0;
        server.send(200, "text/plain", ok ? "replaying" : "empty_or_blocked");
        return;
      }
      if (cmd == "clear") {
        sc_core_teach_clear(&core);
        clearTeachNvs();
        server.send(200, "text/plain", "cleared");
        return;
      }
    }

    // GET /teach summary JSON
    int32_t cnt = sc_core_teach_count(&core);
    String j = "{\"count\":" + String(cnt) +
               ",\"recording\":" + String(core.teach_recording ? "true" : "false") +
               ",\"replaying\":" + String(core.mode == SC_MODE_REPLAY ? "true" : "false") +
               ",\"loop\":" + String(core.replay_loop ? "true" : "false") +
               ",\"segments\":[";
    for (int32_t i = 0; i < cnt; i++) {
      ScTeachSeg s;
      if (sc_core_teach_get_seg(&core, i, &s)) {
        if (i > 0) j += ",";
        j += "{\"idx\":" + String(i) +
             ",\"kind\":\"" + String(sc_seg_kind_name((int32_t)s.kind)) + "\"" +
             ",\"durMs\":" + String(s.dur_ms) +
             ",\"distCm\":" + String(s.target_dist_m * 100.0f, 1) +
             ",\"turnDeg\":" + String(s.target_turn_deg, 1) +
             ",\"roller\":" + String(s.roller_on ? "true" : "false") +
             ",\"hazardEnd\":" + String(s.end_on_hazard ? "true" : "false") + "}";
      }
    }
    j += "]}";
    server.send(200, "application/json", j);
  });

  server.on("/stop", []() {
    bool wasRec = (core.teach_recording != 0);
    brakeMotors();
    delay(80);
    sc_core_stop(&core, (uint32_t)millis());
    if (wasRec) saveTeachToNvs();
    joyX = joyY = 0; joyFresh = false;
    rollerHoldPct = 0; rollerHoldActive = false; rollerHoldExpect = false;
    testActive = false;
    applyRoller();
    stopMotors();
    server.send(200, "text/plain", "ok");
  });

  server.on("/test", []() {
    if (core.mode == SC_MODE_MANUAL) {
      int spd     = max((int)sc_pct_to_wheel(core.cfg.drive_pct), 150);
      testL       = server.arg("l").toInt() * spd;
      testR       = server.arg("r").toInt() * spd;
      testStartMs = millis();
      testActive  = true;
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/ultra", []() {
    String j = "{\"front\":" + String(distF) +
               ",\"rawFront\":" + String(rawF) +
               ",\"left\":" + String(distL) +
               ",\"rawLeft\":" + String(rawL) +
               ",\"baseline\":" + String(core.panel_baseline) +
               ",\"edgeThreshold\":" + String(core.edge_threshold) +
               ",\"obstacleThreshold\":" + String(core.obstacle_threshold) +
               ",\"leftBaseline\":" + String(core.left_baseline) +
               ",\"leftEdgeThreshold\":" + String(core.left_edge_threshold) +
               ",\"leftObstacleThreshold\":" + String(core.left_obstacle_threshold) +
               ",\"leftMode\":\"" + String(core.left_surface_mode ? "SURFACE" : "WALL") + "\"}";
    server.send(200, "application/json", j);
  });

  server.on("/status", []() {
    const char* faultStr = sc_fault_name((int32_t)core.fault);
    int vbat = readVbatMv();
    bool lowBat = (core.fault == SC_FAULT_UNDERVOLT) || (vbat > 0 && vbat < SC_FAULTS_VBAT_MIN_MV);
    int32_t segCnt = sc_core_teach_count(&core);
    int32_t segCur = (core.mode == SC_MODE_REPLAY || core.has_frozen_replay) ? (core.replay_idx + 1) : 0;
    String j = "{\"ver\":\"3.0\"" +
               String(",\"roller\":") + String(core.roller_on ? "true" : "false") +
               ",\"auto\":"       + String(core.mode == SC_MODE_AUTO ? "true" : "false") +
               ",\"override\":"   + String(core.mode == SC_MODE_OVERRIDE ? "true" : "false") +
               ",\"mode\":\""     + String(sc_mode_name((int32_t)core.mode)) + "\"" +
               ",\"fault\":\""    + String(faultStr) + "\"" +
               ",\"faultClear\":" + String(core.fault_cause_active ? "false" : "true") +
               ",\"autoEdge\":"   + String(core.edge_armed ? "true" : "false") +
               ",\"low\":"        + String(lowBat ? "true" : "false") +
               ",\"vbat\":"       + String(vbat) +
               ",\"df\":"         + String(distF) +
               ",\"dl\":"         + String(distL) +
               ",\"hold\":"       + String((rollerHoldActive && rollerHoldPct > 0) ? "true" : "false") +
               ",\"dp\":"         + String(core.cfg.drive_pct) +
               ",\"rp\":"         + String(core.cfg.roller_pct) +
               ",\"phase\":\""    + String(sc_phase_name(&core)) + "\"" +
               ",\"lane\":"       + String((core.auto_active || core.has_frozen_auto) ? core.current_lane : 0) +
               ",\"lanes\":"      + String(core.cfg.total_lanes) +
               ",\"learnedT\":"   + String(core.learned_lane_ms) +
               ",\"vmax\":"       + String((int)(lastOut.v_max_mps * 100.0f)) +
               ",\"base\":"       + String(core.panel_baseline) +
               ",\"edgeT\":"      + String(core.edge_threshold) +
               ",\"obsT\":"       + String(core.obstacle_threshold) +
               ",\"lmode\":\""    + String(core.left_surface_mode ? "SURF" : "WALL") + "\"" +
               ",\"lbase\":"      + String(core.left_baseline) +
               ",\"ledgeT\":"     + String(core.left_edge_threshold) +
               ",\"turnMs\":"     + String(core.cfg.turn90_ms) +
               ",\"shiftMs\":"    + String(core.cfg.shift_ms) +
               ",\"fwdMs\":"      + String(core.cfg.max_fwd_ms) +
               ",\"spd\":"        + String(core.cfg.speed_pct) +
               ",\"tspd\":"       + String(core.cfg.turn_pct) +
               ",\"spdWarn\":"    + String(core.speed_floor_warn ? "true" : "false") +
               ",\"done\":"       + String(core.mission_done ? "true" : "false") +
               ",\"pwmCap\":"     + String(lastOut.active_pwm_cap) +
               ",\"rec\":"        + String(core.teach_recording ? "true" : "false") +
               ",\"rep\":"        + String(core.mode == SC_MODE_REPLAY ? "true" : "false") +
               ",\"repLoop\":"    + String(core.replay_loop ? "true" : "false") +
               ",\"repPaused\":"  + String(core.replay_hazard_paused ? "true" : "false") +
               ",\"segs\":"       + String(segCnt) +
               ",\"segIdx\":"     + String(segCur) +
               ",\"mArmed\":"     + String(core.edge_armed ? "true" : "false") +
               ",\"mRetreat\":"   + String(core.manual_retreat_active ? "true" : "false") +
               ",\"mBlock\":"     + String(core.manual_block_fwd ? "true" : "false") +
               ",\"warn\":\""     + String(core.speed_floor_warn ? "SPEED_BELOW_STICTION_FLOOR" : "") + "\"" +
               ",\"err\":\""      + String(core.fault != SC_FAULT_NONE ? faultStr : "") + "\"}";
    server.send(200, "application/json", j);
  });

  server.begin();
}

// ---------------- SETUP / LOOP ----------------
void setup() {
  Serial.begin(115200);

  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_ROLLER_IN2, OUTPUT);
  pinMode(PIN_TRIG_F, OUTPUT); pinMode(PIN_ECHO_F, INPUT);
  pinMode(PIN_TRIG_L, OUTPUT); pinMode(PIN_ECHO_L, INPUT);

  ledcAttach(PIN_ENA, 1000, 8);
  ledcAttach(PIN_ENB, 1000, 8);
  ledcAttach(PIN_ROLLER_IN1, 1000, 8);

  ScConfig cfg;
  sc_config_preset_610w(&cfg);
  sc_core_init(&core, &cfg);
  memset(&lastOut, 0, sizeof(lastOut));
  loadTeachFromNvs();

  stopMotors();
  applyRoller();
  setupWeb();
  testUltrasonic();
  lastCtrlMs = millis();
  Serial.println("SolarCleaner v3.0 Ready. WiFi: SolarBot (12345678) -> http://192.168.4.1");
}

void loop() {
  server.handleClient();
  bool newFront = updateSensors();
  unsigned long now = millis();

  // 20 ms deterministic S-curve tick, PLUS immediate 0 ms check on fresh front ultrasonic ping
  if (newFront || (now - lastCtrlMs >= (unsigned long)SC_TIMING_CTRL_TICK_MS)) {
    if (now - lastCtrlMs >= (unsigned long)SC_TIMING_CTRL_TICK_MS) {
      lastCtrlMs = now;
    }
    runControlTick(now);
  }

  applyRoller();
  delay(2);
}
