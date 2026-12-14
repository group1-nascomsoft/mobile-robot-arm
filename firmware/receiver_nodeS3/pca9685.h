#pragma once
/*
  pca9685.h  -  PCA9685 I2C servo driver with phase stagger and self-recovery.
*/
#include <Wire.h>
#include "robot_state.h"

int16_t lastSentTick[6] = {-1, -1, -1, -1, -1, -1};
uint32_t i2cErrorCount = 0;
uint32_t pcaRecoveryCount = 0;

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

bool pcaPresent() {
  Wire.beginTransmission(PCA9685_ADDR);
  return Wire.endTransmission() == 0;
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
      pcaRecoveryCount++;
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

// Call periodically when armEngaged is true: catches silent PCA9685 brownout resets
void pcaCheckAndRecover() {
  int16_t mode1 = pcaReadReg(0x00);
  if (mode1 < 0 || (mode1 & 0x10)) {
    i2cErrorCount++;
    Wire.end();
    pcaInit50Hz();
    pcaRecoveryCount++;
    updateAllServosPCA(true);
    logPrint("[PCA RECOVER] PCA9685 re-initialized and servo outputs restored.\n");
  }
}