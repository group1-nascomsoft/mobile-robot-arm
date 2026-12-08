#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>

// ==================== I2C & PCA9685 DRIVER CONFIGURATION ====================
#define I2C_SDA_PIN        4
#define I2C_SCL_PIN        5
#define I2C_CLOCK_HZ       100000  // 100 kHz gives higher noise immunity near motor/servo wires
#define PCA9685_ADDR       0x40
#define WIFI_FIXED_CHANNEL 1

// PCA9685 Channel Assignments (6x MG996R servos)
#define CH_SERVO_BASE      0   // DOF 1: Base Pan
#define CH_SERVO_SHOULDER  1   // DOF 2: Shoulder Pitch
#define CH_SERVO_ELBOW     2   // DOF 3: Elbow Pitch
#define CH_SERVO_WRIST_P   3   // DOF 4: Wrist Pitch
#define CH_SERVO_WRIST_R   4   // DOF 5: Wrist Roll
#define CH_SERVO_GRIPPER   5   // DOF 6: Gripper Claw

// Datasheet pulse span: 500 us (0 deg) to 2500 us (180 deg) at 50 Hz
#define SERVO_MIN_TICK     102.0f
#define SERVO_MAX_TICK     512.0f
// Phase-stagger each channel by 400 ticks (~1.95 ms) so all 6 servos never pull inrush current together
#define PCA_PHASE_STEP     400

// ==================== RESTING POSTURE & UPRIGHT WAKE STANCE ====================
#define READY_BASE_DEG     90.0f
#define READY_SHOULDER_DEG 45.0f
#define READY_ELBOW_DEG    50.0f
#define READY_WRIST_P_DEG  165.0f
#define READY_WRIST_R_DEG  90.0f

// Upright neutral stance used first when waking from a kneeling position
#define WAKE_NEUTRAL_SHOULDER 85.0f
#define WAKE_NEUTRAL_ELBOW    60.0f
#define WAKE_NEUTRAL_WRIST_P  135.0f

// ==================== FULL LOW HORIZONTAL PICKUP & LEVEL POUR POSES ====================
// Exact horizontal invariant: WristP = 160.0 - Shoulder + Elbow
#define PICK_ALIGN_SHOULDER 85.0f
#define PICK_ALIGN_ELBOW    35.0f

#define PICK_LOW_SHOULDER   110.0f
#define PICK_LOW_ELBOW      15.0f

#define POUR_READY_SHOULDER 80.0f
#define POUR_READY_ELBOW    70.0f

// ==================== ANTI-OVERHEAT GRIPPER & POURING ====================
#define GRIPPER_OPEN_ANGLE         35.0f
#define GRIPPER_REST_ANGLE         75.0f
#define GRIPPER_CLOSED_ANGLE       86.0f
#define POUR_TARGET_ANGLE          175.0f

// ==================== REDUCED, JITTER-FREE SERVO SPEEDS ====================
#define SERVO_FRAME_MS             20      // Fixed 50 Hz PCA9685 cadence
#define SERVO_EMA_ALPHA            0.28f   // Smooths manual start/stop edges (eliminates jerk)

#define SMOOTH_WAKE_STEP_DEG       0.40f   // 20.0 deg/s glide
#define SMOOTH_ALIGN_STEP_DEG      0.40f   // 20.0 deg/s
#define SMOOTH_LOWER_STEP_DEG      0.30f   // 15.0 deg/s gentle descent
#define SMOOTH_LIFT_STEP_DEG       0.40f   // 20.0 deg/s controlled lift
#define SMOOTH_GRIPPER_STEP_DEG    0.60f   // Smooth clamp instead of sudden 35->86 snap
#define SMOOTH_POUR_STEP_DEG       0.22f   // 11.0 deg/s spill-free liquid pour tilt

#define LIFT_JOINT_MAX_SPEED       0.45f   // 22.5 deg/s max on Shoulder & Elbow
#define WRIST_JOINT_MAX_SPEED      0.55f   // 27.5 deg/s max on Base, Wrist & Gripper

#define PICK_GRAB_HOLD_TIME_MS     700
#define PICK_TIMEOUT_HOLD_TIME_MS  2000
#define POUR_HOLD_TIME_MS          3500

// ==================== ORIGINAL 4WD DRIVE PWM & DEADZONE TUNING ====================
#define DRIVE_MIN_PWM              135     // Breakaway floor to overcome reverse gearbox friction
#define DRIVE_MAX_PWM              255     // Full 100% duty cycle for balanced forward & reverse
#define JOY_DEADZONE_LOW           1848    // Matches Sender centered deadband
#define JOY_DEADZONE_HIGH          2248
#define JOY_STEER_DEADZONE_LOW     1798
#define JOY_STEER_DEADZONE_HIGH    2298
#define FAILSAFE_TIMEOUT_MS        450

// ==================== ESP32-S3 VISION & L298N MOTOR PINS ====================
#define PIN_CAM_TRIGGER    13  // Input from ESP32-CAM GPIO 13 (Active LOW on target)

#define PIN_ENA            21  // L298N Left Bank PWM Speed
#define PIN_IN1            47  // L298N Left Forward
#define PIN_IN2            48  // L298N Left Reverse

#define PIN_IN3            10  // L298N Right Forward
#define PIN_IN4            11  // L298N Right Reverse
#define PIN_ENB            12  // L298N Right Bank PWM Speed

// ==================== ESP-NOW CONTROL PACKET ====================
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

// Actual smoothed joint angles sent to PCA9685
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

int16_t lastSentTick[6] = {-1, -1, -1, -1, -1, -1};
uint32_t i2cErrorCount = 0;
bool armEngaged = false;

enum MacroState {
  IDLE,
  SAFE_WAKE_HOLD_UPRIGHT,
  SAFE_WAKE_GLIDE_REST,
  PICK_ALIGN,
  PICK_LOWER,
  PICK_GRAB,
  PICK_LIFT_ELBOW,
  PICK_LIFT_SHOULDER,
  PICK_TIMEOUT_WAIT,
  PICK_TIMEOUT_ELBOW,
  PICK_TIMEOUT_SHOULDER,
  POUR_TILT_DOWN,
  POUR_HOLD,
  POUR_TILT_UP,
  E_STOPPED
};
MacroState currentMacroState = IDLE;

bool prevBtnA = false;
bool prevBtnB = false;
bool wasRxConnected = false;
uint32_t prevRxCount = 0;

unsigned long wakeStartTime = 0;
unsigned long lastControlFrameTime = 0;
unsigned long pourStartTime = 0;
unsigned long timeoutStartTime = 0;
unsigned long lastMonitorTime = 0;

// ==================== [CAM ADD] ESP32-CAM RED-OBJECT AUTO-CENTERING ====================
#define CAM_SERIAL               Serial1
#define CAM_UART_RX_PIN          18      // <- ESP32-CAM GPIO 14 (TX)
#define CAM_UART_TX_PIN          17      // unused (needed only to keep UART pin setup explicit)
#define CAM_UART_BAUD            115200
#define CAM_DATA_TIMEOUT_MS      400     // camera data older than this = object lost

#define CAM_BASE_DIR             (-1)    // flip to 1 if the base turns AWAY from the object
#define CAM_BASE_MIN_DEG         20.0f
#define CAM_BASE_MAX_DEG         160.0f
#define CAM_CENTER_ENTER         40      // |x| <= 40/1000 of half-width -> counts as centred
#define CAM_CENTER_EXIT          80      // leaves "centred" only when |x| > 80
#define CAM_CENTER_MSGS          5       // consecutive camera messages needed to call it centred
#define CAM_KP_DEG_PER_PERMILLE  0.004f  // proportional gain
#define CAM_MAX_MSG_STEP_DEG     1.0f    // max correction per camera message
#define CAM_TRACK_STEP_DEG       0.40f   // 20 deg/s, same gentle speed as your macros
#define CAM_LOST_RESET_MS        5000    // object gone this long -> base home goes back to 90
#define CAM_DEFAULT_BASE_DEG     90.0f

float camBaseHome = CAM_DEFAULT_BASE_DEG;
#undef READY_BASE_DEG
#define READY_BASE_DEG (camBaseHome)

bool camFound = false;
int  camEx = 0, camEy = 0, camArea = 0;
unsigned long camLastMsgTime = 0;
unsigned long camLastSeenTime = 0;
bool camNewMsg = false;

float camBaseTarget = CAM_DEFAULT_BASE_DEG;
bool camPrevActive = false;
bool camCentered = false;
int  camCenterCount = 0;
bool camSeenLogged = false;
unsigned long camLastLogTime = 0;

char camLine[48];
uint8_t camLineLen = 0;
bool camLineActive = false;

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

// ==================== PCA9685 I2C DRIVER WITH PHASE STAGGER ====================
uint8_t pcaWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission();
}

int16_t pcaReadReg(uint8_t reg) {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)PCA9685_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

void pcaDisableChannel(uint8_t channel) {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(0x06 + 4 * channel);
  Wire.write(0x00);
  Wire.write(0x00);
  Wire.write(0x00);
  Wire.write(0x10);  // Bit 4 = FULL_OFF
  Wire.endTransmission();
  lastSentTick[channel] = -1;
}

void pcaDisableAllChannels() {
  for (uint8_t ch = 0; ch < 6; ch++) {
    pcaDisableChannel(ch);
  }
}

void pcaInit50Hz() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_CLOCK_HZ);
  Wire.setTimeOut(15);
  pcaWriteReg(0x00, 0x10);  // Sleep to set prescale
  pcaWriteReg(0xFE, 121);   // 50 Hz prescaler
  pcaWriteReg(0x00, 0x20);  // Auto-increment ON, wake up
  delay(5);
  pcaWriteReg(0x01, 0x04);  // Totem-pole output
  for (uint8_t ch = 0; ch < 6; ch++) {
    lastSentTick[ch] = -1;
  }
}

void pcaSetServoAngle(uint8_t channel, float angle, bool forceWrite = false) {
  angle = constrain(angle, 0.0f, 180.0f);
  int16_t pulseTicks = (int16_t)lroundf(
      SERVO_MIN_TICK + (angle / 180.0f) * (SERVO_MAX_TICK - SERVO_MIN_TICK));

  if (!forceWrite && lastSentTick[channel] == pulseTicks) {
    return;
  }

  uint16_t onTick  = (uint16_t)(channel * PCA_PHASE_STEP);
  uint16_t offTick = (onTick + (uint16_t)pulseTicks) & 0x0FFF;

  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(0x06 + 4 * channel);
  Wire.write(onTick & 0xFF);
  Wire.write((onTick >> 8) & 0x0F);
  Wire.write(offTick & 0xFF);
  Wire.write((offTick >> 8) & 0x0F);
  uint8_t err = Wire.endTransmission();

  if (err == 0) {
    lastSentTick[channel] = pulseTicks;
  } else {
    i2cErrorCount++;
    lastSentTick[channel] = -1;
    int16_t mode1 = pcaReadReg(0x00);
    if (mode1 < 0 || (mode1 & 0x10)) {
      Wire.end();
      pcaInit50Hz();
    }
  }
}

void updateAllServosPCA(bool forceWrite = false) {
  pcaSetServoAngle(CH_SERVO_BASE,     angleBase,     forceWrite);
  pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder, forceWrite);
  pcaSetServoAngle(CH_SERVO_ELBOW,    angleElbow,    forceWrite);
  pcaSetServoAngle(CH_SERVO_WRIST_P,  angleWristP,   forceWrite);
  pcaSetServoAngle(CH_SERVO_WRIST_R,  angleWristR,   forceWrite);
  pcaSetServoAngle(CH_SERVO_GRIPPER,  angleGripper,  forceWrite);
}

// ==================== ESP-NOW RECEIVE CALLBACK (DUAL-CORE SAFE) ====================
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
#else
void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
#endif
  if (len == sizeof(ControlPacket)) {
    ControlPacket incoming;
    memcpy(&incoming, incomingData, sizeof(ControlPacket));
    unsigned long nowMs = millis();

    portENTER_CRITICAL(&rxMux);
    bool linkTimedOut = (lastPacketTime == 0) || ((nowMs - lastPacketTime) > FAILSAFE_TIMEOUT_MS);
    if (incoming.seq > lastRxSeq || incoming.seq <= 5 || linkTimedOut) {
      lastRxSeq = incoming.seq;
      memcpy((void *)&rxData, &incoming, sizeof(ControlPacket));
      lastPacketTime = nowMs;
      rxPacketCount++;
    } else {
      staleDroppedCount++;
    }
    portEXIT_CRITICAL(&rxMux);
  }
}

// ==================== MOTION HELPERS & ORIGINAL 4WD L298N DRIVE ====================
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

void driveMotors(int joyY, int joyX) {
  int speedForward = 0;
  int speedTurn = 0;

  if (joyY > JOY_DEADZONE_HIGH) {
    speedForward = map(joyY, JOY_DEADZONE_HIGH, 4095, DRIVE_MIN_PWM, DRIVE_MAX_PWM);
  } else if (joyY < JOY_DEADZONE_LOW) {
    speedForward = map(joyY, 0, JOY_DEADZONE_LOW, -DRIVE_MAX_PWM, -DRIVE_MIN_PWM);
  }

  if (joyX > JOY_STEER_DEADZONE_HIGH) {
    speedTurn = map(joyX, JOY_STEER_DEADZONE_HIGH, 4095, DRIVE_MIN_PWM, DRIVE_MAX_PWM);
  } else if (joyX < JOY_STEER_DEADZONE_LOW) {
    speedTurn = map(joyX, 0, JOY_STEER_DEADZONE_LOW, -DRIVE_MAX_PWM, -DRIVE_MIN_PWM);
  }

  int leftMotor  = constrain(speedForward + speedTurn, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);
  int rightMotor = constrain(speedForward - speedTurn, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);

  // Enforce clean zero inside deadband
  if (abs(leftMotor) < 30)  leftMotor = 0;
  if (abs(rightMotor) < 30) rightMotor = 0;

  currentLeftPWM  = leftMotor;
  currentRightPWM = rightMotor;

  // Left Wheel Bank (OUT1 / OUT2)
  if (leftMotor > 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
    ledcWrite(PIN_ENA, leftMotor);
  } else if (leftMotor < 0) {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
    ledcWrite(PIN_ENA, -leftMotor);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
    ledcWrite(PIN_ENA, 0);
  }

  // Right Wheel Bank (OUT3 / OUT4)
  if (rightMotor > 0) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
    ledcWrite(PIN_ENB, rightMotor);
  } else if (rightMotor < 0) {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
    ledcWrite(PIN_ENB, -rightMotor);
  } else {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, LOW);
    ledcWrite(PIN_ENB, 0);
  }
}

// ==================== [CAM ADD] ESP32-CAM LINK + BASE AUTO-CENTERING ====================
void camUartBegin() {
  CAM_SERIAL.begin(CAM_UART_BAUD, SERIAL_8N1, CAM_UART_RX_PIN, CAM_UART_TX_PIN);
}

void camParseLine() {
  char *star = strchr(camLine, '*');
  if (!star) return;

  uint8_t sum = 0;
  for (char *p = camLine; p < star; p++) sum ^= (uint8_t)*p;
  if ((uint8_t)strtol(star + 1, NULL, 16) != sum) return;
  *star = '\0';

  int f, ex, ey, ap;
  if (sscanf(camLine, "R,%d,%d,%d,%d", &f, &ex, &ey, &ap) != 4) return;

  camFound = (f != 0);
  camEx = ex;
  camEy = ey;
  camArea = ap;
  camLastMsgTime = millis();
  if (camFound) camLastSeenTime = camLastMsgTime;
  camNewMsg = true;
}

void pollCamUart() {
  while (CAM_SERIAL.available() > 0) {
    char c = (char)CAM_SERIAL.read();
    if (c == '$') {
      camLineLen = 0;
      camLineActive = true;
    } else if (!camLineActive) {
      continue;
    } else if (c == '\n' || c == '\r') {
      camLine[camLineLen] = '\0';
      camLineActive = false;
      camParseLine();
    } else if (camLineLen < sizeof(camLine) - 1) {
      camLine[camLineLen++] = c;
    } else {
      camLineActive = false;
    }
  }

  static bool camLinkUp = false;
  static bool camLinkReported = false;
  unsigned long nowMs = millis();
  bool up = (camLastMsgTime != 0) && ((nowMs - camLastMsgTime) <= 1000);
  if (up && !camLinkUp) {
    camLinkUp = true;
    camLinkReported = true;
    logPrint("\n>>> [CAM LINK] ESP32-CAM CONNECTED <<<\n");
  } else if (!up && camLinkUp) {
    camLinkUp = false;
    logPrint("\n>>> [CAM LINK] ESP32-CAM NOT RESPONDING (check camera power and GPIO 18 wire) <<<\n");
  } else if (!up && !camLinkReported && nowMs > 5000) {
    camLinkReported = true;
    logPrint("\n>>> [CAM LINK] No data from ESP32-CAM yet (check camera power, GND and GPIO 18 wire) <<<\n");
  }
}

void camAutoCenterBase(const ControlPacket &pkt, unsigned long now) {
  bool newMsg = camNewMsg;
  camNewMsg = false;

  if (!armEngaged || currentMacroState != IDLE) {
    camPrevActive = false;
    return;
  }

  bool fresh = camFound && (now - camLastMsgTime <= CAM_DATA_TIMEOUT_MS);

  if (!fresh) {
    camPrevActive = false;
    camCentered = false;
    camCenterCount = 0;
    if (camSeenLogged) {
      camSeenLogged = false;
      logPrint("[CAM] Red object lost.\n");
    }
    if (camLastSeenTime != 0 && (now - camLastSeenTime) > CAM_LOST_RESET_MS) {
      camBaseHome = CAM_DEFAULT_BASE_DEG;
    }
    return;
  }

  if (!camSeenLogged) {
    camSeenLogged = true;
    logPrint("[CAM] Red object detected.\n");
  }

  camBaseHome = angleBase;

  bool holdingObject  = (angleGripper >= GRIPPER_CLOSED_ANGLE - 2.0f);
  bool userMovingBase = pkt.modeArm &&
                        (pkt.joyLX > JOY_DEADZONE_HIGH || pkt.joyLX < JOY_DEADZONE_LOW);

  if (holdingObject || userMovingBase) {
    camPrevActive = false;
    camCentered = false;
    camCenterCount = 0;
    return;
  }

  if (!camPrevActive) {
    camPrevActive = true;
    camBaseTarget = angleBase;
    camCenterCount = 0;
    camCentered = false;
  }

  if (newMsg) {
    int absEx = abs(camEx);
    int limit = camCentered ? CAM_CENTER_EXIT : CAM_CENTER_ENTER;

    if (absEx <= limit) {
      camBaseTarget = angleBase;
      if (camCenterCount < 250) camCenterCount++;
    } else {
      camCenterCount = 0;
      float step = constrain(CAM_KP_DEG_PER_PERMILLE * (float)camEx,
                             -CAM_MAX_MSG_STEP_DEG, CAM_MAX_MSG_STEP_DEG) * (float)CAM_BASE_DIR;
      camBaseTarget = constrain(angleBase + step, CAM_BASE_MIN_DEG, CAM_BASE_MAX_DEG);
    }

    bool nowCentered = (camCenterCount >= CAM_CENTER_MSGS);
    if (nowCentered && !camCentered) {
      logPrint("[CAM] Arm centred on red object. Waiting for pick-up command (Button A)...\n");
    }
    camCentered = nowCentered;
  }

  angleBase = approachAngle(angleBase, camBaseTarget, CAM_TRACK_STEP_DEG);
  targetBase = angleBase;
  pcaSetServoAngle(CH_SERVO_BASE, angleBase);

  if (now - camLastLogTime >= 1000) {
    camLastLogTime = now;
    char buf[96];
    snprintf(buf, sizeof(buf), "[CAM] x:%5d area:%4d base:%.1f %s\n",
             camEx, camArea, angleBase, camCentered ? "CENTRED" : "tracking");
    logPrint(buf);
  }
}

// ==================== ANTI-FALLBACK WAKE, HORIZONTAL PICKUP & POUR ====================
void handleMacros(bool modeArm, bool btnA, bool btnB, bool btnC, unsigned long now) {
  if (btnC) {
    currentMacroState = E_STOPPED;
    driveMotors(2048, 2048);
    prevBtnA = btnA;
    prevBtnB = btnB;
    return;
  } else if (currentMacroState == E_STOPPED) {
    currentMacroState = IDLE;
    syncManualTargetsToAngles();
  }

  bool triggerA = (btnA && !prevBtnA);
  bool triggerB = (btnB && !prevBtnB);
  prevBtnA = btnA;
  prevBtnB = btnB;

  if (!armEngaged && (modeArm || triggerA || triggerB)) {
    armEngaged = true;
    angleBase     = READY_BASE_DEG;
    angleShoulder = WAKE_NEUTRAL_SHOULDER;
    angleElbow    = WAKE_NEUTRAL_ELBOW;
    angleWristP   = WAKE_NEUTRAL_WRIST_P;
    angleWristR   = READY_WRIST_R_DEG;
    angleGripper  = GRIPPER_REST_ANGLE;
    syncManualTargetsToAngles();
    updateAllServosPCA(true);

    wakeStartTime = now;
    currentMacroState = SAFE_WAKE_HOLD_UPRIGHT;
    logPrint("\n[SAFE WAKE] Engaging upright neutral stance...\n");
    return;
  }

  switch (currentMacroState) {
    case SAFE_WAKE_HOLD_UPRIGHT:
      if (now - wakeStartTime >= 400) {
        logPrint("[SAFE WAKE] Gliding smoothly to resting posture...\n");
        currentMacroState = SAFE_WAKE_GLIDE_REST;
      }
      break;

    case SAFE_WAKE_GLIDE_REST:
      angleShoulder = approachAngle(angleShoulder, READY_SHOULDER_DEG, SMOOTH_WAKE_STEP_DEG);
      angleElbow    = approachAngle(angleElbow, READY_ELBOW_DEG, SMOOTH_WAKE_STEP_DEG * 0.30f);
      angleWristP   = approachAngle(angleWristP, READY_WRIST_P_DEG, SMOOTH_WAKE_STEP_DEG * 0.80f);
      syncManualTargetsToAngles();
      updateAllServosPCA();

      if (angleShoulder == READY_SHOULDER_DEG && angleElbow == READY_ELBOW_DEG &&
          angleWristP == READY_WRIST_P_DEG) {
        logPrint("[SAFE WAKE COMPLETE] Arm at resting posture.\n");
        currentMacroState = IDLE;
      }
      break;

    case IDLE:
      if (triggerA) {
        logPrint("\n[MACRO A] Extending & leveling gripper horizontally for pickup...\n");
        currentMacroState = PICK_ALIGN;
      } else if (triggerB) {
        logPrint("\n[MACRO B] Starting liquid pour...\n");
        currentMacroState = POUR_TILT_DOWN;
      }
      break;

    case PICK_ALIGN: {
      float targetWristP = computeHorizontalWristP(PICK_ALIGN_SHOULDER, PICK_ALIGN_ELBOW);
      angleBase     = approachAngle(angleBase, READY_BASE_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, PICK_ALIGN_SHOULDER, SMOOTH_ALIGN_STEP_DEG);
      angleElbow    = approachAngle(angleElbow, PICK_ALIGN_ELBOW, SMOOTH_ALIGN_STEP_DEG);
      angleWristP   = approachAngle(angleWristP, targetWristP, SMOOTH_ALIGN_STEP_DEG * 1.3f);
      angleWristR   = approachAngle(angleWristR, READY_WRIST_R_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleGripper  = approachAngle(angleGripper, GRIPPER_OPEN_ANGLE, SMOOTH_GRIPPER_STEP_DEG);
      syncManualTargetsToAngles();
      updateAllServosPCA();

      if (angleBase == READY_BASE_DEG && angleShoulder == PICK_ALIGN_SHOULDER &&
          angleElbow == PICK_ALIGN_ELBOW && fabsf(angleWristP - targetWristP) < 0.1f &&
          angleWristR == READY_WRIST_R_DEG && angleGripper == GRIPPER_OPEN_ANGLE) {
        logPrint("[MACRO A] Lowering horizontally toward container...\n");
        currentMacroState = PICK_LOWER;
      }
      break;
    }

    case PICK_LOWER: {
      bool camBlackTargetLocked = (digitalRead(PIN_CAM_TRIGGER) == LOW);

      if (camBlackTargetLocked) {
        logPrint("[ESP32-CAM] Target locked! Clamping smoothly to 86 deg...\n");
        pourStartTime = now;
        currentMacroState = PICK_GRAB;
      } else {
        angleShoulder = approachAngle(angleShoulder, PICK_LOW_SHOULDER, SMOOTH_LOWER_STEP_DEG);
        angleElbow    = approachAngle(angleElbow, PICK_LOW_ELBOW, SMOOTH_LOWER_STEP_DEG * 0.80f);
        angleWristP   = computeHorizontalWristP(angleShoulder, angleElbow);
        syncManualTargetsToAngles();

        pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
        pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
        pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);

        if (angleShoulder == PICK_LOW_SHOULDER && angleElbow == PICK_LOW_ELBOW) {
          logPrint("[MACRO A TIMEOUT] No target detected. Lifting to rest...\n");
          timeoutStartTime = now;
          currentMacroState = PICK_TIMEOUT_WAIT;
        }
      }
      break;
    }

    case PICK_TIMEOUT_WAIT:
      if (now - timeoutStartTime >= PICK_TIMEOUT_HOLD_TIME_MS) {
        currentMacroState = PICK_TIMEOUT_ELBOW;
      }
      break;

    case PICK_GRAB:
      if (angleGripper != GRIPPER_CLOSED_ANGLE) {
        angleGripper = approachAngle(angleGripper, GRIPPER_CLOSED_ANGLE, SMOOTH_GRIPPER_STEP_DEG);
        targetGripper = angleGripper;
        pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);
        pourStartTime = now;
      } else if (now - pourStartTime >= PICK_GRAB_HOLD_TIME_MS) {
        logPrint("[MACRO A] Stage 1 Lift: Raising Elbow smoothly...\n");
        currentMacroState = PICK_LIFT_ELBOW;
      }
      break;

    case PICK_LIFT_ELBOW:
      angleElbow  = approachAngle(angleElbow, POUR_READY_ELBOW, SMOOTH_LIFT_STEP_DEG);
      angleWristP = computeHorizontalWristP(angleShoulder, angleElbow);
      syncManualTargetsToAngles();
      pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
      pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);

      if (angleElbow == POUR_READY_ELBOW) {
        logPrint("[MACRO A] Stage 2 Lift: Raising Shoulder smoothly...\n");
        currentMacroState = PICK_LIFT_SHOULDER;
      }
      break;

    case PICK_LIFT_SHOULDER:
      angleBase     = approachAngle(angleBase, READY_BASE_DEG, SMOOTH_LIFT_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, POUR_READY_SHOULDER, SMOOTH_LIFT_STEP_DEG);
      angleWristP   = computeHorizontalWristP(angleShoulder, angleElbow);
      angleWristR   = approachAngle(angleWristR, READY_WRIST_R_DEG, SMOOTH_LIFT_STEP_DEG);
      syncManualTargetsToAngles();

      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
      pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);

      if (angleShoulder == POUR_READY_SHOULDER && angleBase == READY_BASE_DEG) {
        logPrint("[MACRO A COMPLETE] Beaker held level at POUR-READY height!\n");
        currentMacroState = IDLE;
      }
      break;

    case PICK_TIMEOUT_ELBOW:
      angleElbow   = approachAngle(angleElbow, READY_ELBOW_DEG, SMOOTH_LIFT_STEP_DEG);
      angleWristP  = computeHorizontalWristP(angleShoulder, angleElbow);
      angleGripper = approachAngle(angleGripper, GRIPPER_REST_ANGLE, SMOOTH_GRIPPER_STEP_DEG);
      syncManualTargetsToAngles();
      pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
      pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);
      pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);

      if (angleElbow == READY_ELBOW_DEG) {
        currentMacroState = PICK_TIMEOUT_SHOULDER;
      }
      break;

    case PICK_TIMEOUT_SHOULDER:
      angleBase     = approachAngle(angleBase, READY_BASE_DEG, SMOOTH_LIFT_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, READY_SHOULDER_DEG, SMOOTH_LIFT_STEP_DEG);
      angleWristP   = computeHorizontalWristP(angleShoulder, angleElbow);
      angleGripper  = approachAngle(angleGripper, GRIPPER_REST_ANGLE, SMOOTH_GRIPPER_STEP_DEG);
      syncManualTargetsToAngles();
      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
      pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);
      pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);

      if (angleShoulder == READY_SHOULDER_DEG && angleBase == READY_BASE_DEG &&
          angleGripper == GRIPPER_REST_ANGLE) {
        currentMacroState = IDLE;
      }
      break;

    case POUR_TILT_DOWN:
      angleWristR = approachAngle(angleWristR, POUR_TARGET_ANGLE, SMOOTH_POUR_STEP_DEG);
      targetWristR = angleWristR;
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
      if (angleWristR == POUR_TARGET_ANGLE) {
        pourStartTime = now;
        currentMacroState = POUR_HOLD;
      }
      break;

    case POUR_HOLD:
      if (now - pourStartTime >= POUR_HOLD_TIME_MS) {
        currentMacroState = POUR_TILT_UP;
      }
      break;

    case POUR_TILT_UP:
      angleWristR = approachAngle(angleWristR, READY_WRIST_R_DEG, SMOOTH_POUR_STEP_DEG);
      targetWristR = angleWristR;
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
      if (angleWristR == READY_WRIST_R_DEG) {
        currentMacroState = IDLE;
      }
      break;

    case E_STOPPED:
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  esp_wifi_set_channel(WIFI_FIXED_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    logPrint("[RX ERROR] ESP-NOW Init Failed!\n");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);

  pinMode(PIN_CAM_TRIGGER, INPUT_PULLUP);
  camUartBegin();
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  ledcAttach(PIN_ENA, 1000, 8);
  ledcAttach(PIN_ENB, 1000, 8);
  driveMotors(2048, 2048);

  pcaInit50Hz();
  pcaDisableAllChannels();
  armEngaged = false;

  logPrint("[RX READY] Full-Power 4WD Drive & Anti-Jitter 6-DOF Arm Ready!\n");
}

void loop() {
  unsigned long now = millis();
  pollCamUart();

  portENTER_CRITICAL(&rxMux);
  unsigned long pktTimeCopy = lastPacketTime;
  uint32_t curRxCopy = rxPacketCount;
  ControlPacket pkt;
  memcpy(&pkt, (const void *)&rxData, sizeof(ControlPacket));
  portEXIT_CRITICAL(&rxMux);

  unsigned long linkAgeMs = (pktTimeCopy == 0) ? 99999 : (now - pktTimeCopy);
  bool isRxConnected = (pktTimeCopy > 0 && linkAgeMs <= FAILSAFE_TIMEOUT_MS);

  if (isRxConnected != wasRxConnected) {
    wasRxConnected = isRxConnected;
    if (isRxConnected) {
      logPrint("\n>>> [RX LINK STATUS] CONNECTED TO CONTROLLER <<<\n");
    } else {
      logPrint("\n>>> [RX LINK STATUS] DISCONNECTED! Failsafe motors stopped <<<\n");
    }
  }

  if (now - lastMonitorTime >= 400) {
    float elapsedSec = (now - lastMonitorTime) / 1000.0f;
    float pktRate = (curRxCopy - prevRxCount) / elapsedSec;
    prevRxCount = curRxCopy;
    lastMonitorTime = now;

    char buf[210];
    snprintf(buf, sizeof(buf),
             "[RX LIVE] Link:%-12s | Rate:%4.1f | Mode:%-5s | L:%4d R:%4d | B:%.0f S:%.0f E:%.0f WP:%.0f WR:%.0f G:%.0f\n",
             isRxConnected ? "CONNECTED" : "DISCONNECTED",
             pktRate,
             pkt.modeArm ? "ARM" : "DRIVE",
             currentLeftPWM, currentRightPWM,
             angleBase, angleShoulder, angleElbow, angleWristP, angleWristR, angleGripper);
    logPrint(buf);
  }

  if (!isRxConnected) {
    driveMotors(2048, 2048);
    delay(2);
    return;
  }

  if (pkt.btnC != 0) {
    handleMacros(pkt.modeArm != 0, pkt.btnA != 0, pkt.btnB != 0, true, now);
    delay(2);
    return;
  }

  if (now - lastControlFrameTime < SERVO_FRAME_MS) {
    delay(1);
    return;
  }
  if (now - lastControlFrameTime > (SERVO_FRAME_MS * 3)) {
    lastControlFrameTime = now - SERVO_FRAME_MS;
  }
  lastControlFrameTime += SERVO_FRAME_MS;

  handleMacros(pkt.modeArm != 0, pkt.btnA != 0, pkt.btnB != 0, false, now);
  camAutoCenterBase(pkt, now);

  if (currentMacroState == IDLE) {
    if (!pkt.modeArm) {
      driveMotors(pkt.joyLY, pkt.joyLX);

      bool ryActive = (pkt.joyRY > JOY_DEADZONE_HIGH || pkt.joyRY < JOY_DEADZONE_LOW);
      bool rxActive = (pkt.joyRX > JOY_DEADZONE_HIGH || pkt.joyRX < JOY_DEADZONE_LOW);

      if ((ryActive || rxActive) && !armEngaged) {
        armEngaged = true;
        syncManualTargetsToAngles();
        pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper, true);
        pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR, true);
      }

      if (armEngaged) {
        targetGripper = updateAngleProportional(targetGripper, pkt.joyRY, WRIST_JOINT_MAX_SPEED,
                                                GRIPPER_OPEN_ANGLE, GRIPPER_CLOSED_ANGLE);
        targetWristR  = updateAngleProportional(targetWristR,  pkt.joyRX, WRIST_JOINT_MAX_SPEED,
                                                0.0f, 180.0f);

        angleGripper = smoothServoEMA(angleGripper, targetGripper);
        angleWristR  = smoothServoEMA(angleWristR,  targetWristR);

        pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);
        pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
      }
    } else {
      driveMotors(2048, 2048);

      targetElbow    = updateAngleProportional(targetElbow,    pkt.joyLY, LIFT_JOINT_MAX_SPEED,  10.0f, 165.0f);
      targetBase     = updateAngleProportional(targetBase,     pkt.joyLX, WRIST_JOINT_MAX_SPEED, 0.0f, 180.0f);
      targetShoulder = updateAngleProportional(targetShoulder, pkt.joyRY, LIFT_JOINT_MAX_SPEED,  35.0f, 130.0f);
      targetWristP   = updateAngleProportional(targetWristP,   pkt.joyRX, WRIST_JOINT_MAX_SPEED, 20.0f, 175.0f);

      angleElbow    = smoothServoEMA(angleElbow,    targetElbow);
      angleBase     = smoothServoEMA(angleBase,     targetBase);
      angleShoulder = smoothServoEMA(angleShoulder, targetShoulder);
      angleWristP   = smoothServoEMA(angleWristP,   targetWristP);

      pcaSetServoAngle(CH_SERVO_ELBOW,    angleElbow);
      pcaSetServoAngle(CH_SERVO_BASE,     angleBase);
      pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
      pcaSetServoAngle(CH_SERVO_WRIST_P,  angleWristP);
    }
  }
}