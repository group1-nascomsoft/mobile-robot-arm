#pragma once
/*
  camera_link.h  -  everything about the ESP32-CAM link.

  The camera sends one text line per frame:
      $R,found,ex,ey,area10,seq,locked,ratio*XX
  XX is the XOR of the text between $ and *, written in hex. Older senders that only give
  the first four numbers are still accepted (they just have no lock information).
*/
#include "robot_state.h"
#include "pca9685.h"

// ---- latest values from the camera ----
bool camFound = false;
int  camEx = 0, camEy = 0;          // thousandths of the half-frame from the grasp point
int  camArea = 0;                   // percent x 10
int  camRatio = 0;                  // percent of the grasp size (100 = at grasp distance)
int  camSeq = 0;
bool camLocked = false;             // the camera's own "aligned at the right size" flag
unsigned long camLastMsgTime = 0;
unsigned long camLastSeenTime = 0;  // last time a line said "found"
bool camNewMsg = false;

int camLockStable = 0;              // consecutive fresh "found and locked" lines
uint32_t camLinesOk = 0, camLinesBad = 0, camLinesMissed = 0;

// ---- idle base-centering state ----
float camBaseTarget = CAM_DEFAULT_BASE_DEG;
bool camPrevActive = false;
bool camCentered = false;
int  camCenterCount = 0;
bool camSeenLogged = false;
unsigned long camLastLogTime = 0;

// ---- line assembly ----
char camLine[64];
uint8_t camLineLen = 0;
bool camLineActive = false;

void camUartBegin() {
  CAM_SERIAL.begin(CAM_UART_BAUD, SERIAL_8N1, CAM_UART_RX_PIN, CAM_UART_TX_PIN);
}

// A line counts as fresh only if the camera says "found" and it arrived recently
bool camFresh(unsigned long now) {
  return camFound && (now - camLastMsgTime <= CAM_DATA_TIMEOUT_MS);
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

  int f, ex, ey, ap, sq = 0, lk = 0, rt = 0;
  int n = sscanf(camLine, "R,%d,%d,%d,%d,%d,%d,%d", &f, &ex, &ey, &ap, &sq, &lk, &rt);
  if (n < 4) { camLinesBad++; return; }
  if (n < 7) { lk = 0; rt = 0; }                      // older sender: no lock information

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
  camLastMsgTime = millis();
  if (camFound) camLastSeenTime = camLastMsgTime;
  camNewMsg = true;
  camLinesOk++;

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
  if (nowMs - camLastMsgTime > CAM_DATA_TIMEOUT_MS) camLockStable = 0;   // no data = no lock

  static bool camLinkUp = false;
  static bool camLinkReported = false;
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

// Idle behaviour: keep the base turned toward the red object. Arm mode only, wrist roll near
// neutral (the image rotates with the roll), never while a macro runs or an object is held.
void camAutoCenterBase(const ControlPacket &pkt, unsigned long now) {
  bool newMsg = camNewMsg;
  camNewMsg = false;

  if (!armEngaged || currentMacroState != IDLE || !pkt.modeArm) {
    camPrevActive = false;
    return;
  }

  bool fresh = camFresh(now);

  if (!fresh) {
    camPrevActive = false;
    camCentered = false;
    camCenterCount = 0;
    if (camSeenLogged) {
      camSeenLogged = false;
      logPrint("[CAM] Red object lost.\n");
    }
    if (camLastSeenTime != 0 && (now - camLastSeenTime) > CAM_LOST_RESET_MS) {
      baseHomeDeg = CAM_DEFAULT_BASE_DEG;
    }
    return;
  }

  if (!camSeenLogged) {
    camSeenLogged = true;
    logPrint("[CAM] Red object detected.\n");
  }

  baseHomeDeg = angleBase;                            // home follows the object

  bool holdingObject  = (angleGripper >= GRIPPER_CLOSED_ANGLE - 2.0f);
  bool userMovingBase = (pkt.joyLX > JOY_DEADZONE_HIGH || pkt.joyLX < JOY_DEADZONE_LOW);
  bool rollNeutral    = fabsf(angleWristR - READY_WRIST_R_DEG) <= CAM_ROLL_NEUTRAL_TOL_DEG;

  if (holdingObject || userMovingBase || !rollNeutral) {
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
      camBaseTarget = constrain(angleBase + camBaseStepFromEx(camEx), CAM_BASE_MIN_DEG, CAM_BASE_MAX_DEG);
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
    char buf[120];
    snprintf(buf, sizeof(buf), "[CAM] ex:%5d ey:%5d ratio:%3d%% base:%.1f %s | ok:%lu bad:%lu missed:%lu\n",
             camEx, camEy, camRatio, angleBase, camCentered ? "CENTRED" : "tracking",
             (unsigned long)camLinesOk, (unsigned long)camLinesBad, (unsigned long)camLinesMissed);
    logPrint(buf);
  }
}
