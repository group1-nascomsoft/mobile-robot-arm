/*
  s3_arm_receiver.ino  -  ESP32-S3: receives the joystick controller over ESP-NOW and runs the
  6-DOF arm (through the PCA9685) and the 4WD chassis (through the L298N). Reads the ESP32-CAM
  over UART and uses it to centre on, approach, and lock onto a red target.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>

#include "config.h"
#include "robot_state.h"
#include "pca9685.h"
#include "drive.h"
#include "camera_link.h"
#include "macros.h"
#include "auto_mode.h"

static void setRxLightPin(int pin, uint8_t val) {
  if (pin >= 0) digitalWrite(pin, val);
}

static void initRxDriveLights() {
  int pins[4] = {PIN_RX_LED_FL, PIN_RX_LED_FR, PIN_RX_LED_RL, PIN_RX_LED_RR};
  for (int i = 0; i < 4; i++) {
    if (pins[i] >= 0) {
      pinMode(pins[i], OUTPUT);
      digitalWrite(pins[i], LOW);
    }
  }
}

static void updateRxDriveLights(bool isRxConnected, bool isArmMode, unsigned long now) {
  uint8_t fl = LOW, fr = LOW, rl = LOW, rr = LOW;

  if (!isRxConnected) {
    uint8_t blinkState = ((now / RX_LED_BLINK_MS) % 2) ? HIGH : LOW;
    fl = fr = rl = rr = blinkState;
  } else if (!isArmMode && currentMacroState == IDLE) {
    if (currentLeftPWM > 25)  { fl = HIGH; rl = HIGH; }
    if (currentRightPWM > 25) { fr = HIGH; rr = HIGH; }
    if (currentLeftPWM < -25 || currentRightPWM < -25) {
      rl = HIGH;
      rr = HIGH;
    }
  }

  setRxLightPin(PIN_RX_LED_FL, fl);
  setRxLightPin(PIN_RX_LED_FR, fr);
  setRxLightPin(PIN_RX_LED_RL, rl);
  setRxLightPin(PIN_RX_LED_RR, rr);
}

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
    if (linkTimedOut) {
      lastRxSeq = 0;
    }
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
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  Serial.setTxBufferSize(1024);                // so the long [RX LIVE] line is never skipped on USB serial
#endif
  Serial.begin(115200);
  delay(800);

  // 1. Outputs first: wheels stopped, servos off, before anything can go wrong
  driveInit();
  initRxDriveLights();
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
  {
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);       // WiFi.macAddress() can return zeros this early
    char macBuf[64];
    snprintf(macBuf, sizeof(macBuf), "[RX] My MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    logPrint(macBuf);
  }
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  esp_wifi_set_channel(WIFI_FIXED_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    while (true) {
      stopMotors();
      updateRxDriveLights(false, false, millis());
      logPrint("[RX ERROR] ESP-NOW init failed. Robot disabled. Reset the board.\n");
      delay(250);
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
      prevBtnA = false;
      prevBtnB = pkt.btnB != 0;
      logPrint("\n>>> [RX LINK STATUS] CONNECTED TO CONTROLLER <<<\n");
    } else {
      logPrint("\n>>> [RX LINK STATUS] DISCONNECTED! Failsafe: wheels stopped, arm holds position <<<\n");
    }
  }

  updateRxDriveLights(isRxConnected, pkt.modeArm != 0, now);

  if (now - lastMonitorTime >= 400) {
    float elapsedSec = (now - lastMonitorTime) / 1000.0f;
    float pktRate = (curRxCopy - prevRxCount) / elapsedSec;
    prevRxCount = curRxCopy;
    lastMonitorTime = now;

    char buf[260];
    snprintf(buf, sizeof(buf),
             "[RX LIVE] Link:%-12s | Rate:%4.1f | Mode:%-5s | Ctrl:%-6s | St:%2d | L:%4d R:%4d | B:%.0f S:%.0f E:%.0f WP:%.0f WR:%.0f G:%.0f | I2Cerr:%lu | Rec:%lu\n",
             isRxConnected ? "CONNECTED" : "DISCONNECTED",
             pktRate,
             pkt.modeArm ? "ARM" : "DRIVE",
             pkt.btnA ? "AUTO" : "MANUAL",
             (int)currentMacroState,
             currentLeftPWM, currentRightPWM,
             angleBase, angleShoulder, angleElbow, angleWristP, angleWristR, angleGripper,
             (unsigned long)i2cErrorCount,
             (unsigned long)pcaRecoveryCount);
    logPrint(buf);
  }

  // ---- Link lost: stop the wheels, abort any macro, hold the arm where it is ----
  if (!isRxConnected) {
    stopMotors();
    autoModeStop();
    abortMacroHold();
    delay(2);
    return;
  }

  // ---- E-stop button ----
  if (pkt.btnC != 0) {
    autoModeStop();
    handleMacros(pkt.modeArm != 0, false, pkt.btnB != 0, true, false, now);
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

  if (armEngaged) {
    pcaCheckAndRecover();
  }

  bool autoActive = (pkt.btnA != 0);
  bool ryActive = (pkt.joyRY > JOY_DEADZONE_HIGH || pkt.joyRY < JOY_DEADZONE_LOW);
  bool rxActive = (pkt.joyRX > JOY_DEADZONE_HIGH || pkt.joyRX < JOY_DEADZONE_LOW);
  // The arm wakes through the safe sequence for AUTO too, in either mode
  bool armRequested = (!armEngaged && (autoActive || (!pkt.modeArm && (ryActive || rxActive))));

  handleMacros(pkt.modeArm != 0, false, pkt.btnB != 0, false, armRequested, now);
  if (!autoActive) {
    camAutoCenterBase(pkt, now);
    autoModeStop();
  }

  // Wheels never move while a macro or the wake sequence is running
  if (currentMacroState != IDLE) {
    if (autoActive) autoState = A_POSE;     // after the macro, AUTO re-poses the arm first
    stopMotors();
    return;
  }

  // ---- AUTO mode (Button A): scan, find red, drive up to it. Sticks are ignored. ----
  if (autoActive) {
    runAutoMode(now);
    return;
  }

  // ---- MANUAL control ----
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