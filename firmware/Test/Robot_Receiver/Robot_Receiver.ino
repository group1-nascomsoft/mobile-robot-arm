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
#define CH_SERVO_BASE      0   // DOF 1: Base Pan (YF6125)
#define CH_SERVO_SHOULDER  1   // DOF 2: Shoulder Pitch (YF6125)
#define CH_SERVO_ELBOW     2   // DOF 3: Elbow Pitch (YF6125)
#define CH_SERVO_WRIST_P   3   // DOF 4: Wrist Pitch (MG996)
#define CH_SERVO_WRIST_R   4   // DOF 5: Wrist Roll (MG996)
#define CH_SERVO_GRIPPER   5   // DOF 6: Gripper Claw (MG996)

// Datasheet spec: 500 us (0 deg) to 2500 us (180 deg) at 50 Hz (12-bit PCA9685 ticks)
#define SERVO_MIN_TICK     102.0f
#define SERVO_MAX_TICK     512.0f

// ==================== SELF-BALANCED FORWARD-POINTING RESTING POSTURE ====================
// Wrist Pitch > 90 deg points forward on your servo; 165 deg levels the gripper & ESP32-CAM ahead
#define READY_BASE_DEG     90.0f   // Centered straight ahead
#define READY_SHOULDER_DEG 35.0f   // Folded 45 deg back over rear base plate (self-balanced CG)
#define READY_ELBOW_DEG    40.0f   // Raises silver forearm nearly vertical over center of base
#define READY_WRIST_P_DEG  175.0f  // Mirrored forward: levels gripper & ESP32-CAM horizontally ahead
#define READY_WRIST_R_DEG  90.0f   // Horizontal gripper jaws

// ==================== ELEVATED POUR-READY POSTURE (AFTER PICKUP) ====================
// Holds the picked beaker high and level forward so you can trim with joysticks or pour immediately
#define POUR_READY_SHOULDER 85.0f
#define POUR_READY_ELBOW    75.0f
#define POUR_READY_WRIST_P  100.0f  // Mirrored forward (180 - 80 = 100 deg)

// ==================== ANTI-OVERHEAT GRIPPER & COMPLETE POURING ====================
#define GRIPPER_OPEN_ANGLE         35.0f   // Wide open jaws
#define GRIPPER_REST_ANGLE         75.0f   // Relaxed closed posture (zero stall heat)
#define GRIPPER_CLOSED_ANGLE       86.0f   // Firm clamp just before 90-deg hard stop
#define POUR_TARGET_ANGLE          175.0f  // Full 85-deg tilt past horizontal to empty beaker

// ==================== SILK-SMOOTH 50 HZ MOTION & SPEED SETTINGS ====================
#define SERVO_FRAME_MS             20      // Exact 50 Hz PCA9685 update rate for silky motion
#define SMOOTH_ALIGN_STEP_DEG      0.45f   // ~22.5 deg/sec smooth approach
#define SMOOTH_LOWER_STEP_DEG      0.35f   // ~17.5 deg/sec ultra-gentle downward scan
#define SMOOTH_LIFT_STEP_DEG       0.35f   // ~17.5 deg/sec spill-free lift to pour-ready pose
#define SMOOTH_POUR_STEP_DEG       0.35f   // ~17.5 deg/sec controlled liquid pouring tilt

#define PICK_GRAB_HOLD_TIME_MS     700     // Settle pause after clamping beaker
#define PICK_TIMEOUT_HOLD_TIME_MS  2000
#define POUR_HOLD_TIME_MS          3500    // 3.5-second hold so beaker drains completely

#define MANUAL_SERVO_SPEED_SCALE   0.50f   // Slow, spill-free manual joystick trim speed
#define DRIVE_MAX_PWM              195     // Smooth 4WD speed cap
#define JOY_DEADZONE_LOW           1800
#define JOY_DEADZONE_HIGH          2300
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

// Current joint angles (initialized to the self-balanced forward-pointing resting posture)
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
  PICK_LIFT_TO_POUR,
  PICK_TIMEOUT_WAIT,
  PICK_TIMEOUT_RETRACT,
  POUR_TILT_DOWN,
  POUR_HOLD,
  POUR_TILT_UP,
  E_STOPPED
};
MacroState currentMacroState = IDLE;

unsigned long lastFrameTime = 0;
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

  if (joyY > JOY_DEADZONE_HIGH)      speedForward = map(joyY, JOY_DEADZONE_HIGH, 4095, 0, DRIVE_MAX_PWM);
  else if (joyY < JOY_DEADZONE_LOW) speedForward = map(joyY, 0, JOY_DEADZONE_LOW, -DRIVE_MAX_PWM, 0);

  if (joyX > JOY_DEADZONE_HIGH)      speedTurn = map(joyX, JOY_DEADZONE_HIGH, 4095, 0, DRIVE_MAX_PWM);
  else if (joyX < JOY_DEADZONE_LOW) speedTurn = map(joyX, 0, JOY_DEADZONE_LOW, -DRIVE_MAX_PWM, 0);

  int leftMotor  = constrain(speedForward + speedTurn, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);
  int rightMotor = constrain(speedForward - speedTurn, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);

  digitalWrite(PIN_IN1, leftMotor > 25 ? HIGH : LOW);
  digitalWrite(PIN_IN2, leftMotor < -25 ? HIGH : LOW);
  ledcWrite(PIN_ENA, abs(leftMotor));

  digitalWrite(PIN_IN3, rightMotor > 25 ? HIGH : LOW);
  digitalWrite(PIN_IN4, rightMotor < -25 ? HIGH : LOW);
  ledcWrite(PIN_ENB, abs(rightMotor));
}

// ==================== SILK-SMOOTH AUTOMATED PICKUP & POUR ====================
void handleMacros(bool btnA, bool btnB, bool btnC) {
  unsigned long now = millis();

  if (btnC) {
    currentMacroState = E_STOPPED;
    driveMotors(2048, 2048);
    return;
  }

  // Run all trajectory updates locked to exact 20 ms (50 Hz) frames for maximum smoothness
  if (now - lastFrameTime < SERVO_FRAME_MS) return;
  lastFrameTime = now;

  switch (currentMacroState) {
    case IDLE:
      if (btnA) {
        Serial.println("[MACRO A] Smoothly extending forward & opening gripper for black beaker...");
        currentMacroState = PICK_ALIGN;
      } else if (btnB) {
        Serial.println("[MACRO B] Pouring from current position...");
        currentMacroState = POUR_TILT_DOWN;
      }
      break;

    case PICK_ALIGN:
      // Wrist Pitch set to 105 deg (mirrored forward) so jaws aim ahead toward beaker
      angleBase     = approachAngle(angleBase, READY_BASE_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, 85.0f, SMOOTH_ALIGN_STEP_DEG);
      angleElbow    = approachAngle(angleElbow, 35.0f, SMOOTH_ALIGN_STEP_DEG);
      angleWristP   = approachAngle(angleWristP, 105.0f, SMOOTH_ALIGN_STEP_DEG);
      angleWristR   = approachAngle(angleWristR, READY_WRIST_R_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleGripper  = approachAngle(angleGripper, GRIPPER_OPEN_ANGLE, 0.70f);
      updateAllServosPCA();

      if (angleBase == READY_BASE_DEG && angleShoulder == 85.0f && angleElbow == 35.0f &&
          angleWristP == 105.0f && angleWristR == READY_WRIST_R_DEG && angleGripper == GRIPPER_OPEN_ANGLE) {
        Serial.println("[MACRO A] Smoothly lowering onto black beaker...");
        currentMacroState = PICK_LOWER;
      }
      break;

    case PICK_LOWER: {
      bool camBlackTargetLocked = (digitalRead(PIN_CAM_TRIGGER) == LOW);

      if (camBlackTargetLocked) {
        Serial.println("[ESP32-CAM] Black beaker locked! Clamping gently at 86 deg...");
        angleGripper = GRIPPER_CLOSED_ANGLE;
        pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);
        pourStartTime = now; // Reuse timer for grab settle pause
        currentMacroState = PICK_GRAB;
      } else {
        // Wrist Pitch settles at 95 deg (mirrored forward) to keep jaws parallel to table
        angleShoulder = approachAngle(angleShoulder, 130.0f, SMOOTH_LOWER_STEP_DEG);
        angleElbow    = approachAngle(angleElbow, 15.0f, SMOOTH_LOWER_STEP_DEG * 0.5f);
        angleWristP   = approachAngle(angleWristP, 95.0f, SMOOTH_LOWER_STEP_DEG * 0.25f);
        pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
        pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
        pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);

        if (angleShoulder >= 130.0f) {
          Serial.println("[MACRO A TIMEOUT] No black target found. Returning to balanced rest...");
          timeoutStartTime = now;
          currentMacroState = PICK_TIMEOUT_WAIT;
        }
      }
      break;
    }

    case PICK_TIMEOUT_WAIT:
      if (now - timeoutStartTime >= PICK_TIMEOUT_HOLD_TIME_MS) {
        currentMacroState = PICK_TIMEOUT_RETRACT;
      }
      break;

    case PICK_GRAB:
      if (now - pourStartTime >= PICK_GRAB_HOLD_TIME_MS) {
        Serial.println("[MACRO A] Lifting beaker smoothly into elevated POUR-READY position...");
        currentMacroState = PICK_LIFT_TO_POUR;
      }
      break;

    case PICK_LIFT_TO_POUR:
      // Smoothly lifts beaker to elevated POUR_READY pose so user can either pour immediately
      // with Button B or fine-tune height/reach using the joysticks in ARM mode
      angleBase     = approachAngle(angleBase, READY_BASE_DEG, SMOOTH_LIFT_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, POUR_READY_SHOULDER, SMOOTH_LIFT_STEP_DEG);
      angleElbow    = approachAngle(angleElbow, POUR_READY_ELBOW, SMOOTH_LIFT_STEP_DEG);
      angleWristP   = approachAngle(angleWristP, POUR_READY_WRIST_P, SMOOTH_LIFT_STEP_DEG);
      angleWristR   = approachAngle(angleWristR, READY_WRIST_R_DEG, SMOOTH_LIFT_STEP_DEG);
      updateAllServosPCA();

      if (angleShoulder == POUR_READY_SHOULDER && angleElbow == POUR_READY_ELBOW &&
          angleWristP == POUR_READY_WRIST_P) {
        Serial.println("[MACRO A COMPLETE] Ready to pour! Adjust with joysticks if needed or press Button B.");
        currentMacroState = IDLE;
      }
      break;

    case PICK_TIMEOUT_RETRACT:
      angleBase     = approachAngle(angleBase, READY_BASE_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, READY_SHOULDER_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleElbow    = approachAngle(angleElbow, READY_ELBOW_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleWristP   = approachAngle(angleWristP, READY_WRIST_P_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleWristR   = approachAngle(angleWristR, READY_WRIST_R_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleGripper  = approachAngle(angleGripper, GRIPPER_REST_ANGLE, 0.60f);
      updateAllServosPCA();

      if (angleBase == READY_BASE_DEG && angleShoulder == READY_SHOULDER_DEG &&
          angleElbow == READY_ELBOW_DEG && angleWristP == READY_WRIST_P_DEG &&
          angleGripper == GRIPPER_REST_ANGLE) {
        currentMacroState = IDLE;
      }
      break;

    case POUR_TILT_DOWN:
      // Keeps your manual joystick height/reach untouched while smoothly tilting Wrist Roll
      angleWristR = approachAngle(angleWristR, POUR_TARGET_ANGLE, SMOOTH_POUR_STEP_DEG);
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
      if (angleWristR == POUR_TARGET_ANGLE) {
        Serial.println("[MACRO B] Holding full pour angle to empty beaker...");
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
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
      if (angleWristR == READY_WRIST_R_DEG) {
        Serial.println("[MACRO B] Pour complete, beaker returned upright!");
        currentMacroState = IDLE;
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

  // Engage the self-balanced forward-pointing resting posture
  pcaInit50Hz();
  pcaSetServoAngle(CH_SERVO_BASE,     angleBase);     delay(40);
  pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder); delay(40);
  pcaSetServoAngle(CH_SERVO_ELBOW,    angleElbow);    delay(40);
  pcaSetServoAngle(CH_SERVO_WRIST_P,  angleWristP);   delay(40);
  pcaSetServoAngle(CH_SERVO_WRIST_R,  angleWristR);   delay(40);
  pcaSetServoAngle(CH_SERVO_GRIPPER,  angleGripper);

  Serial.println("[ESP32-S3 RX] Mirrored Forward Wrist Pitch & Balanced Rest Pose Active!");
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
      // ARM MODE: Motors locked; fine-tune height, reach, pan, and pour position with joysticks
      driveMotors(2048, 2048);
      angleShoulder = updateAngleIncremental(angleShoulder, pkt.joyLY, 35.0f, 145.0f);
      angleGripper  = updateAngleIncremental(angleGripper, pkt.joyLX, GRIPPER_OPEN_ANGLE, GRIPPER_CLOSED_ANGLE);
      angleElbow    = updateAngleIncremental(angleElbow, pkt.joyRY, 15.0f, 165.0f);
      angleWristR   = updateAngleIncremental(angleWristR, pkt.joyRX, 0.0f, 180.0f);

      pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
      pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);
      pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
    }
  }

  delay(15);
}