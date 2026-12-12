#pragma once
/*
  camera_link.h  -  everything about the ESP32-CAM link.

  The camera sends one text line per frame:
      $R,found,ex,ey,area10,seq,locked,ratio,dz*XX
  XX is the XOR of the text between $ and *, written in hex. Older senders with fewer fields are still
  accepted (the missing ones read as "no lock information" and "not calibrated").

  This file only RECEIVES and summarises. Nothing here moves the arm: in manual mode the camera is ignored.
  Auto mode (macros.h) is the only user of these values.
*/
#include "robot_state.h"

// ---- latest values from the camera ----
bool camFound = false;
int  camEx = 0, camEy = 0;          // thousandths of the half-frame from the gripper mouth
int  camArea = 0;                   // percent x 10
int  camRatio = 0;                  // 100 = target at closing depth
int  camDz = CAM_DZ_UNKNOWN;        // mm still to travel to closing depth (CAM_DZ_UNKNOWN = not calibrated)
int  camSeq = 0;
bool camLocked = false;             // the camera's own "aligned and at closing depth" flag
unsigned long camLastMsgTime = 0;

int camFoundStreak = 0;             // consecutive fresh lines that say "found"
int camLockStable = 0;              // consecutive fresh lines that say "found and locked"
uint32_t camLinesOk = 0, camLinesBad = 0, camLinesMissed = 0;

// ---- line assembly ----
char camLine[64];
uint8_t camLineLen = 0;
bool camLineActive = false;

void camUartBegin() {
  CAM_SERIAL.begin(CAM_UART_BAUD, SERIAL_8N1, CAM_UART_RX_PIN, CAM_UART_TX_PIN);
}

// True if any valid line arrived in the last second (the camera is alive, whether or not it sees a target)
bool camLinkAlive(unsigned long now) {
  return camLastMsgTime != 0 && (now - camLastMsgTime) <= 1000;
}

// A line counts as fresh only if the camera says "found" and it arrived recently
bool camFresh(unsigned long now) {
  return camFound && (now - camLastMsgTime <= CAM_DATA_TIMEOUT_MS);
}

// True if the camera has been calibrated (it reports a real distance)
bool camCalibrated() { return camDz != CAM_DZ_UNKNOWN; }

// Is the target close enough to closing depth to stop descending / allow the gripper to close?
bool camAtClosingDepth() {
  return camCalibrated() ? (camDz <= CAM_STOP_DZ_MM) : (camRatio >= CAM_STOP_RATIO);
}

// Base correction (degrees) for one camera line, from the sideways offset
float camBaseStepFromEx(int ex) {
  return constrain(CAM_KP_DEG_PER_PERMILLE * (float)ex,
                   -CAM_MAX_MSG_STEP_DEG, CAM_MAX_MSG_STEP_DEG) * (float)CAM_BASE_DIR;
}

void camParseLine() {
  char *star = strchr(camLine, '*');
  if (!star) { camLinesBad++; return; }

  uint8_t sum = 0;
  for (char *p = camLine; p < star; p++) sum ^= (uint8_t)*p;
  if ((uint8_t)strtol(star + 1, NULL, 16) != sum) { camLinesBad++; return; }
  *star = '\0';

  int f, ex, ey, ap, sq = 0, lk = 0, rt = 0, dz = CAM_DZ_UNKNOWN;
  int n = sscanf(camLine, "R,%d,%d,%d,%d,%d,%d,%d,%d", &f, &ex, &ey, &ap, &sq, &lk, &rt, &dz);
  if (n < 4) { camLinesBad++; return; }
  if (n < 7) { lk = 0; rt = 0; }                      // older sender: no lock information
  if (n < 8) dz = CAM_DZ_UNKNOWN;                     // older sender: no distance

  static int lastSq = -1;
  if (n >= 7) {
    if (lastSq >= 0) camLinesMissed += (uint8_t)(sq - lastSq - 1);
    lastSq = sq;
  }

  camFound  = (f != 0);
  camEx     = ex;
  camEy     = ey;
  camArea   = ap;
  camSeq    = sq;
  camLocked = (lk != 0);
  camRatio  = rt;
  camDz     = dz;
  camLastMsgTime = millis();
  camLinesOk++;

  if (camFound) { if (camFoundStreak < 250) camFoundStreak++; } else camFoundStreak = 0;
  if (camFound && camLocked) { if (camLockStable < 250) camLockStable++; }
  else camLockStable = 0;                             // any non-locked line breaks the streak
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

  unsigned long nowMs = millis();
  if (nowMs - camLastMsgTime > CAM_DATA_TIMEOUT_MS) {  // no data = no target and no lock
    camFoundStreak = 0;
    camLockStable = 0;
  }

  static bool camLinkUp = false;
  static bool camLinkReported = false;
  bool up = camLinkAlive(nowMs);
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