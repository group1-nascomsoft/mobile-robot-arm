#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ==================== ESP32-S3 I2C & PCA9685 CONFIG ====================
#define I2C_SDA_PIN        4
#define I2C_SCL_PIN        5
#define PCA9685_ADDR       0x40

// PCA9685 Channel Assignments (0 to 5)
#define CH_SERVO_BASE      0   // DOF 1: Base Pan
#define CH_SERVO_SHOULDER  1   // DOF 2: Shoulder Pitch
#define CH_SERVO_ELBOW     2   // DOF 3: Elbow Pitch
#define CH_SERVO_WRIST_P   3   // DOF 4: Wrist Pitch
#define CH_SERVO_WRIST_R   4   // DOF 5: Wrist Roll
#define CH_SERVO_GRIPPER   5   // DOF 6: Gripper Claw (Closed at 90 deg)

// 12-bit PWM ticks at 50 Hz (102 = 500 us [0 deg], 307 = 1500 us [90 deg], 512 = 2500 us [180 deg])
#define SERVO_MIN_TICK     102.0f
#define SERVO_MAX_TICK     512.0f

// ==================== LIFT TRAJECTORY TUNING ====================
#define START_BASE_DEG     90.0f
#define START_SHOULDER_DEG 135.0f  // Change to 45.0f if your Shoulder leans forward below 90 deg
#define START_ELBOW_DEG    105.0f
#define START_WRIST_P_DEG  80.0f
#define START_WRIST_R_DEG  90.0f
#define START_GRIPPER_DEG  90.0f   // Calibrated closed resting angle

#define TARGET_UPRIGHT_DEG 90.0f
#define LIFT_DURATION_MS   3500
#define FRAME_PERIOD_MS    20

void pcaWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void pcaInit50Hz() {
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, 400000);
  pcaWriteReg(0x00, 0x10); // Enter sleep mode to configure frequency
  pcaWriteReg(0xFE, 121);  // Prescaler = round(25MHz / (4096 * 50Hz)) - 1 = 121
  pcaWriteReg(0x00, 0x20); // Wake up with auto-increment enabled
  delay(5);
  pcaWriteReg(0x01, 0x04); // Totem-pole output drive
}

void pcaSetServoAngle(uint8_t channel, float angle) {
  angle = constrain(angle, 0.0f, 180.0f);
  uint16_t offTick = (uint16_t)roundf(SERVO_MIN_TICK + (angle / 180.0f) * (SERVO_MAX_TICK - SERVO_MIN_TICK));

  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(0x06 + 4 * channel); // LEDn_ON_L register
  Wire.write(0x00);               // ON time low = 0
  Wire.write(0x00);               // ON time high = 0
  Wire.write(offTick & 0xFF);     // OFF time low
  Wire.write((offTick >> 8) & 0xFF); // OFF time high
  Wire.endTransmission();
}

void setup() {
  Serial.begin(115200);
  delay(800);

  pcaInit50Hz();

  // Staggered attachment avoids initial 5V supply inrush dip
  pcaSetServoAngle(CH_SERVO_BASE, START_BASE_DEG);     delay(40);
  pcaSetServoAngle(CH_SERVO_SHOULDER, START_SHOULDER_DEG); delay(40);
  pcaSetServoAngle(CH_SERVO_ELBOW, START_ELBOW_DEG);   delay(40);
  pcaSetServoAngle(CH_SERVO_WRIST_P, START_WRIST_P_DEG); delay(40);
  pcaSetServoAngle(CH_SERVO_WRIST_R, START_WRIST_R_DEG); delay(40);
  pcaSetServoAngle(CH_SERVO_GRIPPER, START_GRIPPER_DEG);

  Serial.println("[PCA9685] Holding starting pose for 1.5s before simultaneous lift...");
  delay(1500);

  Serial.println("[PCA9685] Lifting all 6 joints simultaneously to 90 degrees upright...");
  unsigned long startTime = millis();

  while (true) {
    unsigned long elapsed = millis() - startTime;
    float t = (float)elapsed / (float)LIFT_DURATION_MS;
    if (t >= 1.0f) t = 1.0f;

    float ease = 0.5f * (1.0f - cosf(PI * t));

    pcaSetServoAngle(CH_SERVO_BASE,     START_BASE_DEG     + (TARGET_UPRIGHT_DEG - START_BASE_DEG)     * ease);
    pcaSetServoAngle(CH_SERVO_SHOULDER, START_SHOULDER_DEG + (TARGET_UPRIGHT_DEG - START_SHOULDER_DEG) * ease);
    pcaSetServoAngle(CH_SERVO_ELBOW,    START_ELBOW_DEG    + (TARGET_UPRIGHT_DEG - START_ELBOW_DEG)    * ease);
    pcaSetServoAngle(CH_SERVO_WRIST_P,  START_WRIST_P_DEG  + (TARGET_UPRIGHT_DEG - START_WRIST_P_DEG)  * ease);
    pcaSetServoAngle(CH_SERVO_WRIST_R,  START_WRIST_R_DEG  + (TARGET_UPRIGHT_DEG - START_WRIST_R_DEG)  * ease);
    pcaSetServoAngle(CH_SERVO_GRIPPER,  START_GRIPPER_DEG  + (TARGET_UPRIGHT_DEG - START_GRIPPER_DEG)  * ease);

    if (t >= 1.0f) break;
    delay(FRAME_PERIOD_MS);
  }

  Serial.println("[COMPLETE] PCA9685 lifted and locked full 6-DOF arm upright at 90 degrees.");
}

void loop() {
  delay(1000);
}