#pragma once
/*
  robot_state.h  -  data shared by every part of the receiver, plus small math helpers.
  All headers in this sketch are included once, in order, from arm_s3_receiver.ino.
*/
#include <Arduino.h>
#include <math.h>
#include "config.h"

// ==================== ESP-NOW CONTROL PACKET (must match the controller sketch) ====================
typedef struct __attribute__((packed)) {
  uint32_t seq;
  uint16_t joyLY;
  uint16_t joyLX;
  uint16_t joyRY;
  uint16_t joyRX;
  uint8_t  modeArm;
  uint8_t  btnA;
  uint8_t  btnB;
  uint8_t  btnC;
} ControlPacket;

portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
volatile ControlPacket rxData = {0, 2048, 2048, 2048, 2048, 0, 0, 0, 0};
volatile unsigned long lastPacketTime = 0;
volatile uint32_t lastRxSeq = 0;
volatile uint32_t rxPacketCount = 0;
volatile uint32_t staleDroppedCount = 0;

// Base angle the arm returns to after macros. It follows the object the camera centred on,
// and falls back to 90 when the object has been gone for a while. (Replaces the old #undef trick.)
float baseHomeDeg = READY_BASE_DEG;

// Actual smoothed joint angles sent to the PCA9685
float angleBase     = READY_BASE_DEG;
float angleShoulder = READY_SHOULDER_DEG;
float angleElbow    = READY_ELBOW_DEG;
float angleWristP   = READY_WRIST_P_DEG;
float angleWristR   = READY_WRIST_R_DEG;
float angleGripper  = GRIPPER_REST_ANGLE;

// Manual target angles (filtered smoothly into angle*)
float targetBase     = READY_BASE_DEG;
float targetShoulder = READY_SHOULDER_DEG;
float targetElbow    = READY_ELBOW_DEG;
float targetWristP   = READY_WRIST_P_DEG;
float targetWristR   = READY_WRIST_R_DEG;
float targetGripper  = GRIPPER_REST_ANGLE;

int currentLeftPWM  = 0;
int currentRightPWM = 0;
bool armEngaged = false;     // true once the arm has been woken (servo pulses are being sent)

enum MacroState {
  IDLE,
  SAFE_WAKE_HOLD_UPRIGHT,
  SAFE_WAKE_GLIDE_REST,
  // ---- auto mode (Button A): PICK_ALIGN ... PICK_TIMEOUT_SHOULDER, in this order ----
  PICK_ALIGN,
  AUTO_SEARCH,
  AUTO_DRIVE,      // Drive chassis toward distant target until within arm reach
  AUTO_CENTER,
  PICK_LOWER,
  PICK_GRAB,
  PICK_LIFT_ELBOW,
  PICK_LIFT_SHOULDER,
  PICK_TIMEOUT_WAIT,
  PICK_TIMEOUT_ELBOW,
  PICK_TIMEOUT_SHOULDER,
  // ---- manual pour (Button B) ----
  POUR_TILT_DOWN,
  POUR_HOLD,
  POUR_TILT_UP,
  E_STOPPED
};
MacroState currentMacroState = IDLE;

// ---- auto-mode search and centring ----
int   searchDir = -1;                // -1 = sweeping toward SEARCH_MIN_DEG, +1 = toward SEARCH_MAX_DEG
int   searchLegs = 0;                // limit-to-limit passes done
unsigned long autoStartTime = 0;
unsigned long autoCenterStart = 0;
unsigned long autoLostStart = 0;     // when the target was first unseen while centring (0 = seen)
unsigned long autoDriveLostStart = 0; // when the target was first unseen while driving (0 = seen)
uint32_t autoSeenMsgs = 0;           // camera line counter value already used for centring
int   autoCenterCount = 0;
bool  autoCentered = false;
float autoBaseTarget = READY_BASE_DEG;

// Inside PICK_LOWER the arm alternates between moving a little and standing still to look
enum LowerPhase { LOWER_LOOK, LOWER_MOVE };
LowerPhase lowerPhase = LOWER_LOOK;
unsigned long lowerPhaseStart = 0;
unsigned long lowerLostStart = 0;    // when the target was first unseen (0 = seen)
unsigned long lowerStallStart = 0;   // when "big enough and centred but not locked" began (0 = no)
bool  lowerMoveDown = false;         // this burst moves shoulder + elbow down
bool  lowerBaseTrim = false;         // this burst trims the base sideways
float lowerBaseTarget = READY_BASE_DEG;

bool prevBtnA = false;
bool prevBtnB = false;
bool wasRxConnected = false;
uint32_t prevRxCount = 0;

unsigned long wakeStartTime = 0;
unsigned long lastControlFrameTime = 0;
unsigned long pourStartTime = 0;
unsigned long timeoutStartTime = 0;
unsigned long lastMonitorTime = 0;

// ==================== Helpers ====================
bool isAutoState(MacroState st) { return st >= PICK_ALIGN && st <= PICK_TIMEOUT_SHOULDER; }

const char *macroName(MacroState st) {
  switch (st) {
    case IDLE: return "MANUAL";
    case SAFE_WAKE_HOLD_UPRIGHT: return "WAKE1";
    case SAFE_WAKE_GLIDE_REST: return "WAKE2";
    case PICK_ALIGN: return "A-LEVEL";
    case AUTO_SEARCH: return "A-SEARCH";
    case AUTO_DRIVE: return "A-DRIVE";
    case AUTO_CENTER: return "A-CENTRE";
    case PICK_LOWER: return "A-LOWER";
    case PICK_GRAB: return "A-GRAB";
    case PICK_LIFT_ELBOW: return "A-LIFT1";
    case PICK_LIFT_SHOULDER: return "A-LIFT2";
    case PICK_TIMEOUT_WAIT: return "A-RETREAT";
    case PICK_TIMEOUT_ELBOW: return "A-RETREAT";
    case PICK_TIMEOUT_SHOULDER: return "A-RETREAT";
    case POUR_TILT_DOWN: return "B-TILT";
    case POUR_HOLD: return "B-HOLD";
    case POUR_TILT_UP: return "B-UNTILT";
    case E_STOPPED: return "E-STOP";
  }
  return "?";
}

bool stickOut(int v) { return v > JOY_DEADZONE_HIGH || v < JOY_DEADZONE_LOW; }

void logPrint(const char *msg) {
  if (Serial.availableForWrite() >= (int)strlen(msg)) {
    Serial.print(msg);
  }
}

float computeHorizontalWristP(float shoulderDeg, float elbowDeg) {
  return constrain(160.0f - shoulderDeg + elbowDeg, 20.0f, 175.0f);
}

void syncManualTargetsToAngles() {
  targetBase     = angleBase;
  targetShoulder = angleShoulder;
  targetElbow    = angleElbow;
  targetWristP   = angleWristP;
  targetWristR   = angleWristR;
  targetGripper  = angleGripper;
}

float approachAngle(float current, float target, float stepSize) {
  if (current < target) return min(current + stepSize, target);
  if (current > target) return max(current - stepSize, target);
  return current;
}

float smoothServoEMA(float current, float target) {
  float diff = target - current;
  if (fabsf(diff) < 0.04f) return target;
  return current + SERVO_EMA_ALPHA * diff;
}

float computeStickRatio(int joyVal, int deadLow, int deadHigh) {
  if (joyVal > deadHigh) {
    return constrain((float)(joyVal - deadHigh) / (float)(4095 - deadHigh), 0.0f, 1.0f);
  }
  if (joyVal < deadLow) {
    return -constrain((float)(deadLow - joyVal) / (float)deadLow, 0.0f, 1.0f);
  }
  return 0.0f;
}

float updateAngleProportional(float currentTarget, int joyVal, float maxSpeed, float limitA, float limitB) {
  float minAngle = min(limitA, limitB);
  float maxAngle = max(limitA, limitB);
  float ratio = computeStickRatio(joyVal, JOY_DEADZONE_LOW, JOY_DEADZONE_HIGH);

  if (ratio != 0.0f) {
    currentTarget += ratio * maxSpeed;
  }
  return constrain(currentTarget, minAngle, maxAngle);
}