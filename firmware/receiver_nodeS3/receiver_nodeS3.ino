/*
  s3_arm_receiver.ino  -  ESP32-S3: receives the joystick controller over ESP-NOW and runs the
  6-DOF arm (through the PCA9685) and the 4WD chassis (through the L298N). Reads the ESP32-CAM
  over UART. The robot starts in MANUAL; Button A starts AUTO MODE (search, centre, pick).

  Files in this folder (keep them together; they are included once, in this order):
    config.h        every pin and setting (tuned motion constants unchanged)
    robot_state.h   shared data and small math helpers
    pca9685.h       servo driver
    drive.h         wheel driver
    camera_link.h   camera line parser and lock/fresh helpers (receive only, moves nothing)
    macros.h        safe wake, auto mode (search/centre/pick), manual pour, E-stop

  Controls (as coded):
    Drive mode: left stick = drive (Y) / turn (X), right stick = gripper (Y) / wrist roll (X)
    Arm mode:   left stick = elbow (Y) / base (X),  right stick = shoulder (Y) / wrist pitch (X)
    Button A = AUTO search-and-pick (ARM mode only; press again or move a stick to cancel)
    Button B = pour (ARM mode only), Button C = E-stop
    After auto mode finishes (or fails) control returns to MANUAL.

  Safety rules built in:
    * wheels are stopped whenever a macro or the wake sequence is running
    * the arm wakes through the safe sequence before ANY arm movement
    * if the controller link drops: wheels stop, any macro is aborted, the arm holds its pose
    * if ESP-NOW fails to start: wheels stay stopped, servos stay off, an error repeats on Serial
*/
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include "config.h"
#include "robot_state.h"
#include "pca9685.h"
#include "drive.h"
#include "camera_link.h"
#include "macros.h"

// ==================== ESP-NOW RECEIVE CALLBACK (dual-core safe) ====================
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

void setup() {
  Serial.begin(115200);
  delay(800);

  // 1. Outputs first: wheels stopped, servos off, before anything can go wrong
  driveInit();
  pcaInit50Hz();
  pcaDisableAllChannels();
  armEngaged = false;
  if (!pcaPresent()) {
    logPrint("[PCA ERROR] PCA9685 not found on I2C (check SDA GPIO 4, SCL GPIO 5, power and ground).\n");
  }

  // 2. Camera link
  camUartBegin();

  // 3. Radio
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_15dBm);
  esp_wifi_set_channel(WIFI_FIXED_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    while (true) {                                   // stop here: no controller means no safe way to run
      stopMotors();
      logPrint("[RX ERROR] ESP-NOW init failed. Robot disabled. Reset the board.\n");
      delay(1000);
    }
  }
  esp_now_register_recv_cb(onDataRecv);

  logPrint("[RX READY] 4WD drive and 6-DOF arm ready. Waiting for the controller...\n");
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
      prevBtnA = pkt.btnA != 0;                      // a button already held at reconnect must not start a macro
      prevBtnB = pkt.btnB != 0;
      logPrint("\n>>> [RX LINK STATUS] CONNECTED TO CONTROLLER <<<\n");
    } else {
      logPrint("\n>>> [RX LINK STATUS] DISCONNECTED! Failsafe: wheels stopped, arm holds position <<<\n");
    }
  }

  if (now - lastMonitorTime >= 400) {
    float elapsedSec = (now - lastMonitorTime) / 1000.0f;
    float pktRate = (curRxCopy - prevRxCount) / elapsedSec;
    prevRxCount = curRxCopy;
    lastMonitorTime = now;

    char buf[240];
    snprintf(buf, sizeof(buf),
             "[RX LIVE] Link:%-12s | Rate:%4.1f | Mode:%-5s | %-9s | L:%4d R:%4d | B:%.0f S:%.0f E:%.0f WP:%.0f WR:%.0f G:%.0f | I2Cerr:%lu | Cam:%s\n",
             isRxConnected ? "CONNECTED" : "DISCONNECTED",
             pktRate,
             pkt.modeArm ? "ARM" : "DRIVE",
             macroName(currentMacroState),
             currentLeftPWM, currentRightPWM,
             angleBase, angleShoulder, angleElbow, angleWristP, angleWristR, angleGripper,
             (unsigned long)i2cErrorCount,
             camLinkAlive(now) ? (camFound ? (camCalibrated() ? "SEES(cal)" : "SEES") : "alive") : "none");
    logPrint(buf);
  }

  // ---- Link lost: stop the wheels, abort any macro, hold the arm where it is ----
  if (!isRxConnected) {
    stopMotors();
    abortMacroHold();
    delay(2);
    return;
  }

  // ---- E-stop button ----
  if (pkt.btnC != 0) {
    handleMacros(pkt.modeArm != 0, pkt.btnA != 0, pkt.btnB != 0, true, false, false, now);
    delay(2);
    return;
  }

  // ---- Fixed 50 Hz control cadence ----
  if (now - lastControlFrameTime < SERVO_FRAME_MS) {
    delay(1);
    return;
  }
  if (now - lastControlFrameTime > (SERVO_FRAME_MS * 3)) {
    lastControlFrameTime = now - SERVO_FRAME_MS;
  }
  lastControlFrameTime += SERVO_FRAME_MS;

  // Right-stick use in drive mode asks to wake the arm (through the safe wake, never directly)
  bool ryActive = (pkt.joyRY > JOY_DEADZONE_HIGH || pkt.joyRY < JOY_DEADZONE_LOW);
  bool rxActive = (pkt.joyRX > JOY_DEADZONE_HIGH || pkt.joyRX < JOY_DEADZONE_LOW);
  bool armRequested = (!pkt.modeArm && !armEngaged && (ryActive || rxActive));

  // Any stick movement in arm mode cancels auto mode (and stops it from starting with a stick deflected)
  bool stickActive = pkt.modeArm && (stickOut(pkt.joyLY) || stickOut(pkt.joyLX) ||
                                     stickOut(pkt.joyRY) || stickOut(pkt.joyRX));

  handleMacros(pkt.modeArm != 0, pkt.btnA != 0, pkt.btnB != 0, false, armRequested, stickActive, now);

// Wheels never move while a macro or the wake sequence is running, EXCEPT during AUTO_DRIVE
  if (currentMacroState != IDLE) {
    if (currentMacroState != AUTO_DRIVE) {
      stopMotors();
    }
    return;
  }

  // ---- Manual control ----
  if (!pkt.modeArm) {
    driveMotors(pkt.joyLY, pkt.joyLX);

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
    stopMotors();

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