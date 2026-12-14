/*
  Solar Panel Cleaning Robot - ESP32-S3 (Precision Autopilot v2.1)
  Manual drive + Dual-Sensor Adaptive Boustrophedon (S-Pattern) Autopilot

  VERIFIED HARDWARE & SCALE PROFILE (8x8 in / 203.2x203.2 mm 4WD PETG/Acrylic Prototype)
    - Chassis: 4WD skid-steer (4x yellow TT geared DC motors, 65 mm rubber tires,
      track ~162 mm, wheelbase ~118 mm, ~1.12 kg w/ dual 2S 18650 Li-Ion packs).
    - Roller: Front-mounted 140 mm spiral bristle brush (48 mm dia) driven by left gearmotor.
    - Front HC-SR04 (TRIG=10, ECHO=11): Mounted on front nose bracket ahead of roller,
      aimed DOWNWARD tilted ~10-15 deg forward toward glass (~6 cm slant baseline).
    - Left HC-SR04 (TRIG=38, ECHO=47): Mounted on front-left lateral L-bracket outrigger
      (~35-40 mm outside left wheel), aimed VERTICALLY DOWNWARD toward glass
      (auto-detects SURFACE_GUARD downward vs WALL_GUARD horizontal if remounted).
    - Scale Target: Canadian Solar 610W N-Type TOPCon (2382 x 1134 x 30 mm, 33.6 kg),
      8 parallel lanes x ~125 mm step-over, 30 mm bare frame drop sensitivity.

  KEY ACCURACY & RELIABILITY UPGRADES (v2.1)
    1. 45 ms Anti-Crosstalk Sensor Scheduler + 3-Sample Median Filter:
       HC-SR04 holds its hardware receiver open for ~38 ms on open-air pings.
       Alternating Front/Left every 45 ms (90 ms per sensor) prevents cross-echo
       interference, while median-of-3 filtering eliminates single-ping spikes.
    2. Sub-1 cm Blind-Spot Fix:
       Nearest-cm rounding with a 1 cm floor for valid pulses (1..57 us) ensures
       direct bumper contact (<1 cm) is never misread as 0 cm and ignored.
    3. Motionless Braked Dual-Sensor Calibration (1.8 s):
       - Roller stays OFF and wheels stay actively short-braked during A_CAL.
       - Both Front and Left fill 3-sample median warm-up before recording once per ping.
       - Adaptive relative thresholds (>= baseline + 3..5 cm) catch bare 30 mm (3 cm)
         panel frame drops without a rigid 12 cm floor.
       - Left sensor auto-detects SURFACE_GUARD (vertical downward) vs WALL_GUARD.
    4. Two-Stage Pre-Brake Hazard Verification + Active Electromagnetic Brake:
       - On first raw hazard ping (0 ms latency), brakeMotors() engages immediately
         and requests an urgent 45 ms front confirmation ping.
       - Left cliff streak protection aborts & backs off if left outrigger hangs over edge.
    5. True Boustrophedon (S-Pattern) Patrol + Left Steering in Both A_FWD & A_SHIFT:
       - 200 ms soft-start ramp prevents nose-up pitch; 130 ms settle brakes turns.
       - 4WD skid-steer defaults tuned for 2382x1134 mm Canadian Solar 610W panel.

  PIN MAP (unchanged hardware wiring)
    ENA=21, IN1..IN4=5,6,7,15, ENB=16, ROLLER=17(PWM)/18(dir)
    TRIG_F=10, ECHO_F=11 (front, downward ~10-15 deg)
    TRIG_L=38, ECHO_L=47 (left, vertical downward outrigger or horizontal wall-guard)
*/

#include <WiFi.h>
#include <WebServer.h>
#include "page.h"

// ---------------- PINS ----------------
#define PIN_ENA        21
#define PIN_IN1        5
#define PIN_IN2        6
#define PIN_IN3        7
#define PIN_IN4        15
#define PIN_ENB        16
#define PIN_ROLLER_IN1 17
#define PIN_ROLLER_IN2 18
#define PIN_TRIG_F     10
#define PIN_ECHO_F     11
#define PIN_TRIG_L     38
#define PIN_ECHO_L     47

// ---------------- MOTOR SETTINGS ----------------
const int  MAX_PWM        = 255;
const int  WHEEL_MIN      = 90;
const int  ROLLER_MAX     = 230;
const int  ROLLER_MIN     = 120;
const int  ROLLER_KICK_MS = 150;

const bool LEFT_INVERT    = false;
const bool RIGHT_INVERT   = true;

// ---------------- SENSOR & AUTO SETTINGS ----------------
// 45 ms > 38 ms HC-SR04 internal timeout -> eliminates cross-sensor 40 kHz echo capture
const unsigned long SENSOR_INTERVAL_MS = 45;
const int           LEFT_WALL_CM       = 6;   // horizontal mode left wall avoidance distance

const unsigned long AUTO_CAL_MS        = 1800;
const unsigned long AUTO_SETTLE_MS     = 130; // active brake pause before/after turns
const unsigned long AUTO_RAMP_MS       = 200; // soft-start ramp to prevent nose-up pitch

// Runtime-tunable autopilot parameters (calibrated for Canadian Solar 610W & 4WD Coulomb physics)
unsigned long autoMaxFwdMs   = 16000; // safety cap per lane (full 2382 mm slope climb)
unsigned long autoBackMs     = 480;   // downhill edge clearance (uphill bottom edge uses 3x = 1440 ms @ 70%)
unsigned long autoTurn90Ms   = 670;   // 90-degree 4WD skid-steer point-turn duration
unsigned long autoShiftMs    = 660;   // ~126 mm step-over for 140 mm roller (~10% overlap)
int           autoSpeedPct   = 55;    // steady-state patrol speed %
int           autoTurnPct    = 76;    // 4WD skid-steer point-turn speed %
int           autoTotalLanes = 9;     // 9 parallel lanes cover 1134 mm Canadian Solar 610W width

// ---------------- STATE ----------------
WebServer server(80);

bool          rollerOn        = false;
bool          autoRun         = false;
int           drivePct        = 80;
int           rollerPct       = 80;
int           rollerHoldPct   = 0;
unsigned long rollerHoldStart = 0;
bool          rollerHoldActive = false;
unsigned long rollerKickStart = 0;
bool          rollerKicking   = false;
int           lastRollerPwm   = 0;

int           joyX = 0, joyY = 0;
unsigned long lastCmdMs = 0;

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
bool          urgentFrontConfirm = false;

// Calibration accumulators (Front + Left)
long          calSum           = 0;
int           calCount         = 0;
int           calMin           = 9999;
int           calMax           = 0;
unsigned long calLastFrontSeen = 0;
int           calWarmupLeft    = 1;

long          calLeftSum       = 0;
int           calLeftCount     = 0;
int           calLeftMin       = 9999;
int           calLeftMax       = 0;
unsigned long calLastLeftSeen  = 0;
int           calLeftWarmup    = 3;

// Two-stage pre-brake edge/obstacle counters
int           edgeHits         = 0;
int           obsHits          = 0;
unsigned long lastFrontSeen    = 0;
int           leftEdgeStreak   = 0;
unsigned long lastLeftSeen     = 0;
bool          leftCliffAbort   = false;

enum AutoPhase {
  A_CAL,
  A_FWD,
  A_BACK,
  A_SETTLE,
  A_TURN1,
  A_SHIFT,
  A_TURN2,
  A_DONE
};

AutoPhase     autoPhase             = A_DONE;
AutoPhase     nextAutoPhase         = A_DONE;
unsigned long autoPhaseMs           = 0;
bool          turnRight             = true;
int           autoCyclesLeft        = 0;
int           autoCurrentLane       = 0;
bool          autoEdgeArmed         = false;
bool          abortAfterBack        = false;

int           panelBaseline         = 0;
int           edgeThreshold         = 12;
int           obstacleThreshold     = 3;

bool          leftSurfaceMode       = false;
int           leftBaseline          = 0;
int           leftEdgeThreshold     = 10;
int           leftObstacleThreshold = 3;

String        calFailMsg            = "";

// ---------------- SPEED MAPPING ----------------
int pctToWheel(int pct)  { return pct <= 0 ? 0 : map(pct, 1, 100, WHEEL_MIN,  MAX_PWM);    }
int pctToRoller(int pct) { return pct <= 0 ? 0 : map(pct, 1, 100, ROLLER_MIN, ROLLER_MAX); }
int driveMax()           { return pctToWheel(drivePct); }

int softRampSpeed(int targetPwm, unsigned long elapsedMs) {
  if (targetPwm <= WHEEL_MIN || elapsedMs >= AUTO_RAMP_MS) return targetPwm;
  return WHEEL_MIN + (int)((long)(targetPwm - WHEEL_MIN) * elapsedMs / AUTO_RAMP_MS);
}

// ---------------- MOTORS ----------------
void setSide(int in1, int in2, int pwmPin, int speed, bool invert) {
  if (invert) speed = -speed;
  speed = constrain(speed, -MAX_PWM, MAX_PWM);
  if (speed > 0)      { digitalWrite(in1, HIGH); digitalWrite(in2, LOW); }
  else if (speed < 0) { digitalWrite(in1, LOW);  digitalWrite(in2, HIGH); }
  else                { digitalWrite(in1, LOW);  digitalWrite(in2, LOW); }
  ledcWrite(pwmPin, abs(speed));
}

// Active electromagnetic short-brake (prevents sliding/coasting on tilted glass panels)
void brakeSide(int in1, int in2, int pwmPin) {
  digitalWrite(in1, HIGH);
  digitalWrite(in2, HIGH);
  ledcWrite(pwmPin, MAX_PWM);
}

void drive(int left, int right) {
  setSide(PIN_IN1, PIN_IN2, PIN_ENA, left,  LEFT_INVERT);
  setSide(PIN_IN3, PIN_IN4, PIN_ENB, right, RIGHT_INVERT);
}

void brakeMotors() {
  brakeSide(PIN_IN1, PIN_IN2, PIN_ENA);
  brakeSide(PIN_IN3, PIN_IN4, PIN_ENB);
}

void stopMotors() { drive(0, 0); }

void applyRoller() {
  digitalWrite(PIN_ROLLER_IN2, LOW);
  unsigned long now = millis();
  if (rollerHoldActive && (now - rollerHoldStart > 600)) {
    rollerHoldActive = false;
    rollerHoldPct = 0;
  }
  int pct = 0;
  if (rollerHoldActive && rollerHoldPct > 0) pct = rollerHoldPct;
  else if (rollerOn)                         pct = rollerPct;

  int pwm = pctToRoller(pct);
  if (pwm > 0 && lastRollerPwm == 0) {
    rollerKicking = true;
    rollerKickStart = now;
  }
  if (pwm == 0 || (rollerKicking && (now - rollerKickStart >= ROLLER_KICK_MS))) {
    rollerKicking = false;
  }
  lastRollerPwm = pwm;
  ledcWrite(PIN_ROLLER_IN1, (pwm > 0 && rollerKicking) ? ROLLER_MAX : pwm);
}

// ---------------- SENSORS ----------------
int median3(int a, int b, int c) {
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

int readCmRaw(int trig, int echo) {
  // If previous 38 ms HC-SR04 hardware echo cycle is still active, treat as open-air
  if (digitalRead(echo) == HIGH) return 999;

  digitalWrite(trig, LOW);  delayMicroseconds(3);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long d = pulseIn(echo, HIGH, 6500); // ~112 cm range
  if (d == 0) return 999;
  int cm = (int)((d + 29) / 58);               // nearest integer cm
  return (cm < 1) ? 1 : cm;                    // sub-1 cm contact -> 1 cm (never 0)
}

void updateSensors() {
  static unsigned long lastSensorMs = 0;
  static bool readFrontNext = true;
  unsigned long now = millis();
  if (now - lastSensorMs < SENSOR_INTERVAL_MS) return;
  lastSensorMs = now;

  bool doFront = urgentFrontConfirm ? true : readFrontNext;
  if (urgentFrontConfirm) {
    urgentFrontConfirm = false;
    readFrontNext = false; // alternate to Left on next normal slot
  } else {
    readFrontNext = !readFrontNext;
  }

  if (doFront) {
    rawF = readCmRaw(PIN_TRIG_F, PIN_ECHO_F);
    histF[0] = histF[1]; histF[1] = histF[2]; histF[2] = rawF;
    distF = median3(histF[0], histF[1], histF[2]);
    frontReadCount++;
  } else {
    rawL = readCmRaw(PIN_TRIG_L, PIN_ECHO_L);
    histL[0] = histL[1]; histL[1] = histL[2]; histL[2] = rawL;
    distL = median3(histL[0], histL[1], histL[2]);
    leftReadCount++;
  }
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
  Serial.println("(999 = open air / no echo within 112 cm)");
}

// ---------------- AUTOPILOT ----------------
const char* phaseName() {
  if (!autoRun) return calFailMsg.length() > 0 ? "CAL_FAIL" : "IDLE";
  switch (autoPhase) {
    case A_CAL:    return "CAL";
    case A_FWD:    return (edgeHits > 0 || obsHits > 0) ? "CHECK" : "LANE";
    case A_BACK:   return "BACK";
    case A_SETTLE: return "SETTLE";
    case A_TURN1:
    case A_TURN2:  return "TURN";
    case A_SHIFT:  return (edgeHits > 0 || obsHits > 0) ? "CHECK" : "SHIFT";
    default:       return "IDLE";
  }
}

void resetFrontHazardFilter() {
  edgeHits = 0;
  obsHits  = 0;
  lastFrontSeen = frontReadCount;
  urgentFrontConfirm = false;
  leftEdgeStreak = 0;
  lastLeftSeen   = leftReadCount;
  leftCliffAbort = false;
}

void enterSettle(AutoPhase afterSettle) {
  brakeMotors();
  autoPhase     = A_SETTLE;
  nextAutoPhase = afterSettle;
  autoPhaseMs   = millis();
}

void autoStop() {
  autoRun            = false;
  autoPhase          = A_DONE;
  autoEdgeArmed      = false;
  urgentFrontConfirm = false;
  stopMotors();
  Serial.println("=== AUTO: stopped ===");
}

void autoStart() {
  autoRun         = true;
  rollerOn        = false; // keep roller OFF during motionless calibration!
  autoPhase       = A_CAL;
  autoPhaseMs     = millis();
  autoCyclesLeft  = autoTotalLanes;
  autoCurrentLane = 1;
  turnRight       = true;
  autoEdgeArmed   = false;
  abortAfterBack  = false;
  panelBaseline   = 0;
  calFailMsg      = "";

  // Reset ultrasonic histories so stale pre-start readings never leak into calibration
  rawF = rawL = distF = distL = 999;
  for (int i = 0; i < 3; i++) { histF[i] = 999; histL[i] = 999; }

  calSum           = 0;
  calCount         = 0;
  calMin           = 9999;
  calMax           = 0;
  calLastFrontSeen = frontReadCount;
  calWarmupLeft    = 3; // fill 3-sample median buffer with fresh pings first

  calLeftSum       = 0;
  calLeftCount     = 0;
  calLeftMin       = 9999;
  calLeftMax       = 0;
  calLastLeftSeen  = leftReadCount;
  calLeftWarmup    = 3;

  resetFrontHazardFilter();

  joyX = joyY = 0;
  brakeMotors(); // hold robot steady on tilted solar panel during calibration
  Serial.println("=== AUTO: calibrating (1.8 s, motionless & braked) ===");
}

void failCalibration(const char* msg) {
  calFailMsg = msg;
  Serial.printf("CALIBRATION FAILED: %s\n", msg);
  rollerOn = false;
  autoStop();
}

void autoCalibrate(unsigned long elapsed) {
  brakeMotors();

  // Strictly record 1 median-filtered sample per NEW Front hardware ping (immune to single-ping noise outliers)
  if (frontReadCount != calLastFrontSeen) {
    calLastFrontSeen = frontReadCount;
    if (calWarmupLeft > 0) {
      calWarmupLeft--;
    } else if (distF >= 1 && distF <= 120) {
      calSum += distF;
      calCount++;
      if (distF < calMin) calMin = distF;
      if (distF > calMax) calMax = distF;
    }
  }

  // Strictly record 1 median-filtered sample per NEW Left hardware ping (with 3-ping warmup)
  if (leftReadCount != calLastLeftSeen) {
    calLastLeftSeen = leftReadCount;
    if (calLeftWarmup > 0) {
      calLeftWarmup--;
    } else if (distL >= 2 && distL <= 35) {
      calLeftSum += distL;
      calLeftCount++;
      if (distL < calLeftMin) calLeftMin = distL;
      if (distL > calLeftMax) calLeftMax = distL;
    }
  }

  if (elapsed < AUTO_CAL_MS) return;

  // Validate Front sensor quality
  if (calCount < 8) {
    failCalibration("NO FRONT ECHO - TILT SENSOR DOWN 10 DEG");
    return;
  }
  int spreadF = calMax - calMin;
  if (spreadF > 8) {
    failCalibration("UNSTABLE BASELINE - KEEP ROBOT STILL");
    return;
  }

  panelBaseline = (int)((calSum + calCount / 2) / calCount);
  if (panelBaseline < 3) {
    failCalibration("FRONT SENSOR TOO CLOSE (<3 CM)");
    return;
  }

  // Adaptive relative thresholds (works even on low-profile 6 cm roof rails)
  int edgeMargin    = constrain(spreadF + 2, 3, 5);
  edgeThreshold     = panelBaseline + edgeMargin;
  obstacleThreshold = max(1, panelBaseline - max(2, spreadF + 2));
  if (obstacleThreshold >= panelBaseline - 1) {
    obstacleThreshold = max(1, panelBaseline - 2);
  }

  // Auto-detect Left sensor geometry (Vertical downward outrigger vs Horizontal open-air)
  int spreadL = (calLeftCount > 0) ? (calLeftMax - calLeftMin) : 999;
  if (calLeftCount >= 6 && spreadL <= 8) {
    leftSurfaceMode       = true;
    leftBaseline          = (int)((calLeftSum + calLeftCount / 2) / calLeftCount);
    leftEdgeThreshold     = leftBaseline + constrain(spreadL + 2, 3, 5);
    leftObstacleThreshold = max(1, leftBaseline - 2);
  } else {
    leftSurfaceMode       = false; // Horizontal mode: 999 = open air, no right-circling!
    leftBaseline          = 0;
    leftEdgeThreshold     = 999;
    leftObstacleThreshold = LEFT_WALL_CM;
  }

  Serial.printf("Front Baseline: %d cm (min %d, max %d, %d pings) -> Edge >=%d cm, Obs <=%d cm\n",
                panelBaseline, calMin, calMax, calCount, edgeThreshold, obstacleThreshold);
  Serial.printf("Left Mode: %s (baseline %d cm, edge >=%d cm, %d pings)\n",
                leftSurfaceMode ? "SURFACE_GUARD" : "WALL_GUARD", leftBaseline, leftEdgeThreshold, calLeftCount);
  Serial.println("=== AUTO: patrol armed & running ===");

  autoEdgeArmed = true;
  rollerOn      = true; // start cleaning roller only after calibration succeeds
  resetFrontHazardFilter();
  autoPhase     = A_FWD;
  autoPhaseMs   = millis();
}

// Evaluates front hazards with 0 ms Pre-Brake on 1st hit and 45 ms multi-ping confirmation.
// 999 dropouts & <=2 cm noise spikes require 3 pings while stationary-braked; solid drops confirm in 2.
// Returns: 0 = clear, 1 = pre-braking (confirming), 2 = confirmed hazard (stopped & braked)
int checkFrontHazard() {
  int edgeReq = (rawF == 999) ? 3 : 2;
  int obsReq  = (rawF <= 2)   ? 3 : 2;

  if (frontReadCount != lastFrontSeen) {
    lastFrontSeen = frontReadCount;
    bool edgeNow = (rawF == 999) || (rawF >= edgeThreshold);
    bool obsNow  = (rawF <= obstacleThreshold);

    edgeHits = edgeNow ? (edgeHits + 1) : 0;
    obsHits  = obsNow  ? (obsHits  + 1) : 0;

    if ((edgeHits > 0 && edgeHits < edgeReq) || (obsHits > 0 && obsHits < obsReq)) {
      // Stage 1: instant active brake + request urgent 45 ms front confirmation ping
      brakeMotors();
      urgentFrontConfirm = true;
    }
  }

  if (edgeHits >= edgeReq || obsHits >= obsReq) {
    brakeMotors();
    Serial.printf("HAZARD CONFIRMED [%s]: rawF=%d distF=%d (edge>=%d, obs<=%d, base=%d)\n",
                  (obsHits >= obsReq) ? "OBSTACLE" : "EDGE",
                  rawF, distF, edgeThreshold, obstacleThreshold, panelBaseline);
    return 2;
  }
  if (edgeHits > 0 || obsHits > 0) {
    brakeMotors(); // hold position during 45 ms confirmation window
    urgentFrontConfirm = true;
    return 1;
  }
  return 0;
}

int computeLeftSteeringBias(int baseSpeed) {
  if (leftSurfaceMode) {
    bool lEdge = (distL == 999) || (distL >= leftEdgeThreshold);
    bool lObs  = (distL <= leftObstacleThreshold);
    if (leftReadCount != lastLeftSeen) {
      lastLeftSeen   = leftReadCount;
      leftEdgeStreak = lEdge ? (leftEdgeStreak + 1) : 0;
      if (leftEdgeStreak >= 6) leftCliffAbort = true;
    }
    return (leftEdgeStreak >= 2 || lObs) ? (baseSpeed / 4) : 0;
  } else {
    leftEdgeStreak = 0;
    leftCliffAbort = false;
    // Horizontal wall-avoidance mode: ONLY steer right if a wall/frame is close on the left
    bool lWall = (distL < 999) && (distL <= LEFT_WALL_CM);
    return lWall ? (baseSpeed / 5) : 0;
  }
}

void autoStep() {
  updateSensors();

  unsigned long now     = millis();
  unsigned long elapsed = now - autoPhaseMs;
  int cruiseSpeed       = pctToWheel(autoSpeedPct);
  int turnSpeed         = pctToWheel(autoTurnPct);

  switch (autoPhase) {
    case A_CAL:
      autoCalibrate(elapsed);
      break;

    case A_FWD: {
      int hazard = checkFrontHazard();
      if (hazard == 2) {
        resetFrontHazardFilter();
        abortAfterBack = (autoCyclesLeft <= 1); // after final lane, back off edge & park
        autoPhase      = A_BACK;
        autoPhaseMs    = now;
        return;
      }
      if (hazard == 1) return; // actively braked while confirming 45 ms ping

      int spd  = softRampSpeed(cruiseSpeed, elapsed);
      int bias = computeLeftSteeringBias(spd);
      if (leftCliffAbort) {
        brakeMotors();
        Serial.printf("LEFT CLIFF ABORT in A_FWD: distL=%d (ledge>=%d) -> backing up\n", distL, leftEdgeThreshold);
        resetFrontHazardFilter();
        abortAfterBack = (autoCyclesLeft <= 1);
        autoPhase      = A_BACK;
        autoPhaseMs    = now;
        return;
      }
      drive(constrain(spd + bias, -MAX_PWM, MAX_PWM),
            constrain(spd - bias, -MAX_PWM, MAX_PWM));

      if (elapsed >= autoMaxFwdMs) {
        resetFrontHazardFilter();
        if (autoCyclesLeft <= 1) {
          Serial.println("=== AUTO: final timed lane complete ===");
          brakeMotors();
          delay(120);
          rollerOn = false;
          autoStop();
        } else {
          enterSettle(A_TURN1);
        }
      }
      break;
    }

    case A_BACK: {
      // Uphill reverse away from bottom edge (turnRight==false) uses 3x @ 70% to absorb downhill turn drift
      bool uphillBack = (!abortAfterBack && !turnRight);
      unsigned long backTarget = uphillBack ? (autoBackMs * 3) : autoBackMs;
      int backSpeed = uphillBack ? pctToWheel(70) : cruiseSpeed;
      if (elapsed >= backTarget) {
        brakeMotors();
        if (abortAfterBack || autoCyclesLeft <= 1) {
          Serial.println("=== AUTO: cleaning patrol complete ===");
          delay(120);
          rollerOn = false;
          autoStop();
        } else {
          enterSettle(A_TURN1);
        }
        return;
      }
      drive(-backSpeed, -backSpeed);
      break;
    }

    case A_SETTLE: {
      brakeMotors();
      if (elapsed >= AUTO_SETTLE_MS) {
        resetFrontHazardFilter();
        autoPhase   = nextAutoPhase;
        autoPhaseMs = now;
      }
      break;
    }

    case A_TURN1: {
      if (elapsed >= autoTurn90Ms) {
        enterSettle(A_SHIFT);
        return;
      }
      if (turnRight) drive(turnSpeed, -turnSpeed);
      else           drive(-turnSpeed, turnSpeed);
      break;
    }

    case A_SHIFT: {
      // Lateral step-over to next lane is also protected against side panel edges!
      int hazard = checkFrontHazard();
      if (hazard == 2) {
        Serial.println("SIDE BOUNDARY reached during lane shift -> backing up safely & parking");
        resetFrontHazardFilter();
        abortAfterBack = true;
        autoPhase      = A_BACK;
        autoPhaseMs    = now;
        return;
      }
      if (hazard == 1) return;

      int spd  = softRampSpeed(cruiseSpeed, elapsed);
      int bias = computeLeftSteeringBias(spd);
      if (leftCliffAbort) {
        brakeMotors();
        Serial.printf("LEFT CLIFF ABORT in A_SHIFT: distL=%d (ledge>=%d) -> safe park\n", distL, leftEdgeThreshold);
        resetFrontHazardFilter();
        abortAfterBack = true;
        autoPhase      = A_BACK;
        autoPhaseMs    = now;
        return;
      }
      drive(constrain(spd + bias, -MAX_PWM, MAX_PWM),
            constrain(spd - bias, -MAX_PWM, MAX_PWM));

      if (elapsed >= autoShiftMs) {
        enterSettle(A_TURN2);
      }
      break;
    }

    case A_TURN2: {
      if (elapsed >= autoTurn90Ms) {
        turnRight = !turnRight; // alternate turn direction for S-pattern lawnmower sweep
        autoCyclesLeft--;
        autoCurrentLane++;
        if (autoCyclesLeft <= 0) {
          Serial.println("=== AUTO: complete ===");
          brakeMotors();
          delay(120);
          rollerOn = false;
          autoStop();
        } else {
          enterSettle(A_FWD);
        }
        return;
      }
      if (turnRight) drive(turnSpeed, -turnSpeed);
      else           drive(-turnSpeed, turnSpeed);
      break;
    }

    case A_DONE:
      stopMotors();
      break;
  }

  delay(4);
}

// ---------------- WEB ----------------
void setupWeb() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP("SolarBot", "12345678");

  server.on("/", []() { server.send_P(200, "text/html", PAGE); });

  server.on("/drive", []() {
    if (!autoRun) {
      joyX = constrain(server.arg("x").toInt(), -100, 100);
      joyY = constrain(server.arg("y").toInt(), -100, 100);
      lastCmdMs = millis();
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/speed", []() {
    if (server.hasArg("d")) drivePct  = constrain(server.arg("d").toInt(), 0, 100);
    if (server.hasArg("r")) rollerPct = constrain(server.arg("r").toInt(), 0, 100);
    server.send(200, "text/plain", "ok");
  });

  server.on("/roller", []() {
    if (!autoRun || autoPhase != A_CAL) {
      rollerOn = server.arg("on").toInt() == 1;
    }
    server.send(200, "text/plain", "ok");
  });

  server.on("/rhold", []() {
    int p = constrain(server.arg("p").toInt(), 0, 100);
    rollerHoldPct    = p;
    rollerHoldActive = (p > 0);
    rollerHoldStart  = millis();
    server.send(200, "text/plain", "ok");
  });

  server.on("/auto", []() {
    if (!autoRun) autoStart();
    server.send(200, "text/plain", autoEdgeArmed ? "edge" : "calibrating");
  });

  server.on("/autocfg", []() {
    if (server.hasArg("turn"))  autoTurn90Ms   = constrain(server.arg("turn").toInt(),  200, 2500);
    if (server.hasArg("shift")) autoShiftMs    = constrain(server.arg("shift").toInt(), 200, 3000);
    if (server.hasArg("back"))  autoBackMs     = constrain(server.arg("back").toInt(),  150, 1500);
    if (server.hasArg("fwd"))   autoMaxFwdMs   = constrain(server.arg("fwd").toInt(),  1000, 30000);
    if (server.hasArg("lanes")) autoTotalLanes = constrain(server.arg("lanes").toInt(),   1, 16);
    if (server.hasArg("spd"))   autoSpeedPct   = constrain(server.arg("spd").toInt(),    25, 100);
    if (server.hasArg("tspd"))  autoTurnPct    = constrain(server.arg("tspd").toInt(),   40, 100);
    server.send(200, "text/plain", "ok");
  });

  server.on("/stop", []() {
    brakeMotors();
    delay(80);
    autoStop();
    calFailMsg       = "";
    rollerOn         = false;
    joyX = joyY      = 0;
    rollerHoldPct    = 0;
    rollerHoldActive = false;
    testActive       = false;
    applyRoller();
    server.send(200, "text/plain", "ok");
  });

  server.on("/test", []() {
    if (!autoRun) {
      int spd     = max(driveMax(), 150);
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
               ",\"baseline\":" + String(panelBaseline) +
               ",\"edgeThreshold\":" + String(edgeThreshold) +
               ",\"obstacleThreshold\":" + String(obstacleThreshold) +
               ",\"leftBaseline\":" + String(leftBaseline) +
               ",\"leftEdgeThreshold\":" + String(leftEdgeThreshold) +
               ",\"leftObstacleThreshold\":" + String(leftObstacleThreshold) +
               ",\"leftMode\":\"" + String(leftSurfaceMode ? "SURFACE" : "WALL") + "\"}";
    server.send(200, "application/json", j);
  });

  server.on("/status", []() {
    String j = "{\"roller\":"   + String(rollerOn ? "true" : "false") +
               ",\"auto\":"     + String(autoRun ? "true" : "false") +
               ",\"autoEdge\":" + String(autoEdgeArmed ? "true" : "false") +
               ",\"low\":false" +
               ",\"df\":"       + String(distF) +
               ",\"dl\":"       + String(distL) +
               ",\"hold\":"     + String((rollerHoldActive && rollerHoldPct > 0) ? "true" : "false") +
               ",\"dp\":"       + String(drivePct) +
               ",\"rp\":"       + String(rollerPct) +
               ",\"phase\":\""  + String(phaseName()) + "\"" +
               ",\"lane\":"     + String(autoRun ? autoCurrentLane : 0) +
               ",\"lanes\":"    + String(autoTotalLanes) +
               ",\"base\":"     + String(panelBaseline) +
               ",\"edgeT\":"    + String(edgeThreshold) +
               ",\"obsT\":"     + String(obstacleThreshold) +
               ",\"lmode\":\""  + String(leftSurfaceMode ? "SURF" : "WALL") + "\"" +
               ",\"lbase\":"    + String(leftBaseline) +
               ",\"ledgeT\":"   + String(leftEdgeThreshold) +
               ",\"turnMs\":"   + String(autoTurn90Ms) +
               ",\"shiftMs\":"  + String(autoShiftMs) +
               ",\"fwdMs\":"    + String(autoMaxFwdMs) +
               ",\"spd\":"      + String(autoSpeedPct) +
               ",\"err\":\""    + calFailMsg + "\"}";
    server.send(200, "application/json", j);
  });

  server.begin();
}

// ---------------- HELPERS ----------------
void pump() { server.handleClient(); }

int joyToWheel(int v) {
  v = constrain(v, -100, 100);
  int a = abs(v);
  int top = driveMax();
  if (a < 8 || top <= 0) return 0;
  int mag = map(a, 8, 100, min(WHEEL_MIN, top), top);
  return v > 0 ? mag : -mag;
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
  stopMotors();
  applyRoller();

  setupWeb();
  testUltrasonic();
  Serial.println("Ready. WiFi: SolarBot (pass: 12345678), open http://192.168.4.1");
}

void loop() {
  pump();
  applyRoller();
  updateSensors();

  if (autoRun) { autoStep(); return; }

  unsigned long now = millis();
  if (testActive) {
    if (now - testStartMs < 1000) {
      drive(testL, testR);
      delay(10);
      return;
    }
    testActive = false;
    stopMotors();
  }

  if (now - lastCmdMs > 600) { joyX = 0; joyY = 0; }
  int left  = joyToWheel(joyY + joyX);
  int right = joyToWheel(joyY - joyX);
  drive(left, right);
  delay(10);
}
