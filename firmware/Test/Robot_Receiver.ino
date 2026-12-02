#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <math.h>

// ==================== I2C & PCA9685 DRIVER CONFIGURATION ====================
#define I2C_SDA_PIN        4
#define I2C_SCL_PIN        5
#define PCA9685_ADDR       0x40

// PCA9685 Channel Assignments (Channels 0 to 5)
#define CH_SERVO_BASE      0   // DOF 1: Base Pan
#define CH_SERVO_SHOULDER  1   // DOF 2: Shoulder Pitch
#define CH_SERVO_ELBOW     2   // DOF 3: Elbow Pitch
#define CH_SERVO_WRIST_P   3   // DOF 4: Wrist Pitch
#define CH_SERVO_WRIST_R   4   // DOF 5: Wrist Roll
#define CH_SERVO_GRIPPER   5   // DOF 6: Gripper Claw

// 12-bit PWM ticks at 50 Hz (102 = 500 us [0 deg], 307 = 1500 us [90 deg], 512 = 2500 us [180 deg])
#define SERVO_MIN_TICK     102.0f
#define SERVO_MAX_TICK     512.0f

// ==================== FORWARD-LOOKING READY POSTURE (FROM YOUR PHOTO) ====================
// Adjust any angle across 90 deg (e.g. 40 <-> 140) only if a specific horn was mounted reversed
#define READY_BASE_DEG     90.0f   // Straight forward over front bumper
#define READY_SHOULDER_DEG 40.0f   // Folded backward (~50 deg from vertical) for low center of gravity
#define READY_ELBOW_DEG    155.0f  // Angled forward to elevate forearm
#define READY_WRIST_P_DEG  75.0f   // Leveled horizontally so ESP32-CAM looks straight ahead
#define READY_WRIST_R_DEG  90.0f   // Horizontal gripper jaws, servo underneath

// ==================== ANTI-OVERHEAT GRIPPER CALIBRATION ====================
// Your gripper closes around 90 deg and opens toward 35 deg.
// Stopping clamp at 86 deg prevents stall current and servo overheating!
#define GRIPPER_OPEN_ANGLE         35.0f  // Wide open jaws
#define GRIPPER_REST_ANGLE         75.0f  // Relaxed driving posture (zero stall current)
#define GRIPPER_CLOSED_ANGLE       86.0f  // Firm clamp just before 90-deg hard mechanical stop

#define STARTUP_MOVE_MS            2200   // Smooth 2.2s transition into ready pose on power-on
#define PICK_ALIGN_STEP_DELAY_MS   20
#define PICK_LOWER_STEP_DELAY_MS   30
#define PICK_GRAB_HOLD_TIME_MS     450
#define PICK_LIFT_STEP_DELAY_MS    25
#define PICK_TIMEOUT_HOLD_TIME_MS  2500
#define PICK_RETRACT_STEP_DELAY_MS 25

#define POUR_STEP_DELAY_MS         30
#define POUR_HOLD_TIME_MS          3000

#define JOY_DEADZONE_LOW           1800
#define JOY_DEADZONE_HIGH          2300
#define MANUAL_SERVO_SPEED_SCALE   1.2f
#define FAILSAFE_TIMEOUT_MS        350

// ==================== ESP32-S3 VISION & L298N MOTOR PINS ====================
#define PIN_CAM_TRIGGER    13  // Input from ESP32-CAM GPIO 13 (Active LOW on black target)

#define PIN_ENA            21  // L298N Left Bank PWM Speed
#define PIN_IN1            47  // L298N Left Forward
#define PIN_IN2            48  // L298N Left Reverse
#define PIN_IN3            45  // L298N Right Forward
#define PIN_IN4            35  // L298N Right Reverse
#define PIN_ENB            19  // L298N Right Bank PWM Speed

// ==================== ESP-NOW CONTROL PACKET (MATCHES ESP32 TX) ====================
typedef struct __attribute__((packed)) {
  uint16_t joyLY;
  uint16_t joyLX;
  uint16_t joyRY;
  uint16_t joyRX;
  uint8_t  modeArm;
  uint8_t  btnA;
  uint8_t  btnB;
  uint8_t  btnC;
} ControlPacket;

volatile ControlPacket rxData = {2048, 2048, 2048, 2048, 0, 0, 0, 0};
volatile unsigned long lastPacketTime = 0;

// Current joint angles (initialized to the Forward-Looking Ready Posture)
float angleBase     = READY_BASE_DEG;
float angleShoulder = READY_SHOULDER_DEG;
float angleElbow    = READY_ELBOW_DEG;
float angleWristP   = READY_WRIST_P_DEG;
float angleWristR   = READY_WRIST_R_DEG;
float angleGripper  = GRIPPER_REST_ANGLE;

enum MacroState {
  IDLE,
  PICK_ALIGN,
  PICK_LOWER,
  PICK_GRAB,
  PICK_LIFT,
  PICK_TIMEOUT_WAIT,
  PICK_TIMEOUT_RETRACT,
  POUR_TILT_DOWN,
  POUR_HOLD,
  POUR_TILT_UP,
  E_STOPPED
};
MacroState currentMacroState = IDLE;

unsigned long lastStepTime = 0;
unsigned long pourStartTime = 0;
unsigned long timeoutStartTime = 0;

// ==================== PCA9685 LOW-LEVEL I2C DRIVER ====================
void pcaWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void pcaInit50Hz() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
  pcaWriteReg(0x00, 0x10); // Sleep mode to set prescaler
  pcaWriteReg(0xFE, 121);  // Prescaler = round(25MHz / (4096 * 50Hz)) - 1 = 121
  pcaWriteReg(0x00, 0x20); // Wake up with auto-increment enabled
  delay(5);
  pcaWriteReg(0x01, 0x04); // Totem-pole output drive
}

void pcaSetServoAngle(uint8_t channel, float angle) {
  angle = constrain(angle, 0.0f, 180.0f);
  uint16_t offTick = (uint16_t)roundf(SERVO_MIN_TICK + (angle / 180.0f) * (SERVO_MAX_TICK - SERVO_MIN_TICK));

  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(0x06 + 4 * channel);     // LEDn_ON_L register
  Wire.write(0x00);                   // ON time low = 0
  Wire.write(0x00);                   // ON time high = 0
  Wire.write(offTick & 0xFF);         // OFF time low
  Wire.write((offTick >> 8) & 0xFF);  // OFF time high
  Wire.endTransmission();
}

void updateAllServosPCA() {
  pcaSetServoAngle(CH_SERVO_BASE,     angleBase);
  pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
  pcaSetServoAngle(CH_SERVO_ELBOW,    angleElbow);
  pcaSetServoAngle(CH_SERVO_WRIST_P,  angleWristP);
  pcaSetServoAngle(CH_SERVO_WRIST_R,  angleWristR);
  pcaSetServoAngle(CH_SERVO_GRIPPER,  angleGripper);
}

// Smooth simultaneous S-curve move into the Forward-Looking Ready Pose on boot
void moveToReadyPoseSmooth() {
  float startBase     = 90.0f;
  float startShoulder = 90.0f;
  float startElbow    = 90.0f;
  float startWristP   = 90.0f;
  float startWristR   = 90.0f;
  float startGripper  = GRIPPER_REST_ANGLE;

  unsigned long startTime = millis();
  while (true) {
    float t = (float)(millis() - startTime) / (float)STARTUP_MOVE_MS;
    if (t >= 1.0f) t = 1.0f;
    float ease = 0.5f * (1.0f - cosf(PI * t));

    angleBase     = startBase     + (READY_BASE_DEG     - startBase)     * ease;
    angleShoulder = startShoulder + (READY_SHOULDER_DEG - startShoulder) * ease;
    angleElbow    = startElbow    + (READY_ELBOW_DEG    - startElbow)    * ease;
    angleWristP   = startWristP   + (READY_WRIST_P_DEG  - startWristP)   * ease;
    angleWristR   = startWristR   + (READY_WRIST_R_DEG  - startWristR)   * ease;
    angleGripper  = startGripper  + (GRIPPER_REST_ANGLE - startGripper)  * ease;

    updateAllServosPCA();
    if (t >= 1.0f) break;
    delay(20);
  }
}

// ==================== ESP-NOW RECEIVE CALLBACK ====================
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
void onDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
#else
void onDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
#endif
  if (len == sizeof(ControlPacket)) {
    memcpy((void *)&rxData, incomingData, sizeof(ControlPacket));
    lastPacketTime = millis();
  }
}

// ==================== MOTION HELPERS & L298N DRIVE ====================
float approachAngle(float current, float target, float stepSize) {
  if (current < target) return min(current + stepSize, target);
  if (current > target) return max(current - stepSize, target);
  return current;
}

float updateAngleIncremental(float currentAngle, int joyVal, float limitA, float limitB) {
  float minAngle = min(limitA, limitB);
  float maxAngle = max(limitA, limitB);

  if (joyVal > JOY_DEADZONE_HIGH) {
    currentAngle += map(joyVal, JOY_DEADZONE_HIGH, 4095, 0, 100) * 0.01f * MANUAL_SERVO_SPEED_SCALE;
  } else if (joyVal < JOY_DEADZONE_LOW) {
    currentAngle -= map(joyVal, 0, JOY_DEADZONE_LOW, 100, 0) * 0.01f * MANUAL_SERVO_SPEED_SCALE;
  }
  return constrain(currentAngle, minAngle, maxAngle);
}

void driveMotors(int joyY, int joyX) {
  int speedForward = 0;
  int speedTurn = 0;

  if (joyY > JOY_DEADZONE_HIGH)      speedForward = map(joyY, JOY_DEADZONE_HIGH, 4095, 0, 255);
  else if (joyY < JOY_DEADZONE_LOW) speedForward = map(joyY, 0, JOY_DEADZONE_LOW, -255, 0);

  if (joyX > JOY_DEADZONE_HIGH)      speedTurn = map(joyX, JOY_DEADZONE_HIGH, 4095, 0, 255);
  else if (joyX < JOY_DEADZONE_LOW) speedTurn = map(joyX, 0, JOY_DEADZONE_LOW, -255, 0);

  int leftMotor  = constrain(speedForward + speedTurn, -255, 255);
  int rightMotor = constrain(speedForward - speedTurn, -255, 255);

  digitalWrite(PIN_IN1, leftMotor > 25 ? HIGH : LOW);
  digitalWrite(PIN_IN2, leftMotor < -25 ? HIGH : LOW);
  ledcWrite(PIN_ENA, abs(leftMotor));

  digitalWrite(PIN_IN3, rightMotor > 25 ? HIGH : LOW);
  digitalWrite(PIN_IN4, rightMotor < -25 ? HIGH : LOW);
  ledcWrite(PIN_ENB, abs(rightMotor));
}

// ==================== AUTOMATED PICKUP & POUR STATE MACHINE ====================
void handleMacros(bool btnA, bool btnB, bool btnC) {
  unsigned long now = millis();

  if (btnC) {
    currentMacroState = E_STOPPED;
    driveMotors(2048, 2048);
    return;
  }

  switch (currentMacroState) {
    case IDLE:
      if (btnA) {
        Serial.println("[MACRO A] Extending forward & opening gripper (35 deg) for black target...");
        lastStepTime = now;
        currentMacroState = PICK_ALIGN;
      } else if (btnB) {
        Serial.println("[MACRO B] Starting gentle pour sequence...");
        lastStepTime = now;
        currentMacroState = POUR_TILT_DOWN;
      }
      break;

    case PICK_ALIGN:
      if (now - lastStepTime >= PICK_ALIGN_STEP_DELAY_MS) {
        lastStepTime = now;
        angleBase     = approachAngle(angleBase, READY_BASE_DEG, 1.0f);
        angleShoulder = approachAngle(angleShoulder, 75.0f, 1.0f);
        angleElbow    = approachAngle(angleElbow, 110.0f, 1.0f);
        angleWristP   = approachAngle(angleWristP, 75.0f, 1.0f);
        angleWristR   = approachAngle(angleWristR, 90.0f, 1.0f);
        angleGripper  = approachAngle(angleGripper, GRIPPER_OPEN_ANGLE, 1.5f);
        updateAllServosPCA();

        if (angleBase == READY_BASE_DEG && angleShoulder == 75.0f && angleElbow == 110.0f &&
            angleWristP == 75.0f && angleWristR == 90.0f && angleGripper == GRIPPER_OPEN_ANGLE) {
          Serial.println("[MACRO A] Reaching down & scanning for black container...");
          currentMacroState = PICK_LOWER;
        }
      }
      break;

    case PICK_LOWER:
      if (now - lastStepTime >= PICK_LOWER_STEP_DELAY_MS) {
        lastStepTime = now;
        bool camBlackTargetLocked = (digitalRead(PIN_CAM_TRIGGER) == LOW);

        if (camBlackTargetLocked) {
          Serial.println("[ESP32-CAM] Black container locked in jaws! Clamping safely at 86 deg...");
          angleGripper = GRIPPER_CLOSED_ANGLE;
          pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);
          lastStepTime = now;
          currentMacroState = PICK_GRAB;
        } else {
          angleShoulder += 1.0f;
          pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
          if (angleShoulder >= 135.0f) {
            Serial.println("[MACRO A TIMEOUT] No black target detected. Retracting to ready pose...");
            timeoutStartTime = now;
            currentMacroState = PICK_TIMEOUT_WAIT;
          }
        }
      }
      break;

    case PICK_TIMEOUT_WAIT:
      if (now - timeoutStartTime >= PICK_TIMEOUT_HOLD_TIME_MS) {
        lastStepTime = now;
        currentMacroState = PICK_TIMEOUT_RETRACT;
      }
      break;

    case PICK_GRAB:
      if (now - lastStepTime >= PICK_GRAB_HOLD_TIME_MS) {
        lastStepTime = now;
        currentMacroState = PICK_LIFT;
      }
      break;

    case PICK_LIFT:
      if (now - lastStepTime >= PICK_LIFT_STEP_DELAY_MS) {
        lastStepTime = now;
        angleBase     = approachAngle(angleBase, READY_BASE_DEG, 1.0f);
        angleShoulder = approachAngle(angleShoulder, READY_SHOULDER_DEG, 1.0f);
        angleElbow    = approachAngle(angleElbow, READY_ELBOW_DEG, 1.0f);
        angleWristP   = approachAngle(angleWristP, READY_WRIST_P_DEG, 1.0f);
        angleWristR   = approachAngle(angleWristR, READY_WRIST_R_DEG, 1.0f);
        updateAllServosPCA();

        if (angleShoulder == READY_SHOULDER_DEG && angleElbow == READY_ELBOW_DEG &&
            angleWristP == READY_WRIST_P_DEG) {
          Serial.println("[MACRO A] Black container secured in forward-looking carry pose!");
          currentMacroState = IDLE;
        }
      }
      break;

    case PICK_TIMEOUT_RETRACT:
      if (now - lastStepTime >= PICK_RETRACT_STEP_DELAY_MS) {
        lastStepTime = now;
        angleBase     = approachAngle(angleBase, READY_BASE_DEG, 1.0f);
        angleShoulder = approachAngle(angleShoulder, READY_SHOULDER_DEG, 1.0f);
        angleElbow    = approachAngle(angleElbow, READY_ELBOW_DEG, 1.0f);
        angleWristP   = approachAngle(angleWristP, READY_WRIST_P_DEG, 1.0f);
        angleWristR   = approachAngle(angleWristR, READY_WRIST_R_DEG, 1.0f);
        angleGripper  = approachAngle(angleGripper, GRIPPER_REST_ANGLE, 1.5f);
        updateAllServosPCA();

        if (angleBase == READY_BASE_DEG && angleShoulder == READY_SHOULDER_DEG &&
            angleElbow == READY_ELBOW_DEG && angleWristP == READY_WRIST_P_DEG &&
            angleGripper == GRIPPER_REST_ANGLE) {
          currentMacroState = IDLE;
        }
      }
      break;

    case POUR_TILT_DOWN:
      if (now - lastStepTime >= POUR_STEP_DELAY_MS) {
        lastStepTime = now;
        angleWristR += 1.0f;
        pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
        if (angleWristR >= 135.0f) {
          pourStartTime = now;
          currentMacroState = POUR_HOLD;
        }
      }
      break;

    case POUR_HOLD:
      if (now - pourStartTime >= POUR_HOLD_TIME_MS) {
        lastStepTime = now;
        currentMacroState = POUR_TILT_UP;
      }
      break;

    case POUR_TILT_UP:
      if (now - lastStepTime >= POUR_STEP_DELAY_MS) {
        lastStepTime = now;
        angleWristR -= 1.0f;
        pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
        if (angleWristR <= READY_WRIST_R_DEG) {
          currentMacroState = IDLE;
        }
      }
      break;

    case E_STOPPED:
      if (!btnC) currentMacroState = IDLE;
      break;
  }
}

void setup() {
  Serial.begin(115200);
  delay(800);

  WiFi.mode(WIFI_STA);
  if (esp_now_init() != ESP_OK) {
    Serial.println("[ERROR] ESP-NOW Init Failed!");
    return;
  }
  esp_now_register_recv_cb(onDataRecv);

  pinMode(PIN_CAM_TRIGGER, INPUT_PULLUP);
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  ledcAttach(PIN_ENA, 1000, 8);
  ledcAttach(PIN_ENB, 1000, 8);
  driveMotors(2048, 2048);

  // Initialize PCA9685 and smoothly fold into the Forward-Looking Ready Posture
  pcaInit50Hz();
  moveToReadyPoseSmooth();

  Serial.println("[ESP32-S3 RX] Forward-Looking Ready Pose & Cool Gripper Active!");
}

void loop() {
  if (millis() - lastPacketTime > FAILSAFE_TIMEOUT_MS) {
    driveMotors(2048, 2048);
    delay(15);
    return;
  }

  ControlPacket pkt;
  noInterrupts();
  memcpy(&pkt, (const void *)&rxData, sizeof(ControlPacket));
  interrupts();

  handleMacros(pkt.btnA, pkt.btnB, pkt.btnC);

  if (currentMacroState == IDLE) {
    if (!pkt.modeArm) {
      // DRIVE MODE: Left stick drives 4WD base; Right stick pans Base & pitches Wrist
      driveMotors(pkt.joyLY, pkt.joyLX);
      angleBase   = updateAngleIncremental(angleBase, pkt.joyRX, 0.0f, 180.0f);
      angleWristP = updateAngleIncremental(angleWristP, pkt.joyRY, 0.0f, 180.0f);
      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);
    } else {
      // ARM MODE: Motors locked; Left stick = Shoulder & Gripper (35..86 deg), Right stick = Elbow & Wrist Roll
      driveMotors(2048, 2048);
      angleShoulder = updateAngleIncremental(angleShoulder, pkt.joyLY, 25.0f, 155.0f);
      angleGripper  = updateAngleIncremental(angleGripper, pkt.joyLX, GRIPPER_OPEN_ANGLE, GRIPPER_CLOSED_ANGLE);
      angleElbow    = updateAngleIncremental(angleElbow, pkt.joyRY, 25.0f, 165.0f);
      angleWristR   = updateAngleIncremental(angleWristR, pkt.joyRX, 0.0f, 180.0f);

      pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
      pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);
      pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
    }
  }

  delay(15);
}