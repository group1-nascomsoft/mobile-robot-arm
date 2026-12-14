#pragma once
/*
  camera_link.h  -  everything about the ESP32-CAM link.
  Supports both the binary VisionPacket protocol (vision_protocol.h) and
  legacy ASCII "$R,found,ex,ey,area10,seq,locked,ratio*XX" lines.
*/
#include "robot_state.h"
#include "pca9685.h"

#if __has_include("vision_protocol.h")
  #include "vision_protocol.h"
  using VisPacketRaw = VisionPacket;
  static inline uint8_t visCrc8(const VisPacketRaw &p) { return visionCrc(p); }
  static const uint8_t VIS_START        = VISION_START;
  static const uint8_t VIS_FLAG_TRACKED = VISION_FLAG_TRACKED;
  static const uint8_t VIS_FLAG_LOCKED  = VISION_FLAG_LOCKED;
  static const uint8_t VIS_FLAG_GEO     = VISION_FLAG_GEO;
#else
  static const uint8_t  VIS_START        = 0xA5;
  static const uint8_t  VIS_FLAG_TRACKED = 0x01;
  static const uint8_t  VIS_FLAG_LOCKED  = 0x02;
  static const uint8_t  VIS_FLAG_GEO     = 0x04;

  typedef struct __attribute__((packed)) {
    uint8_t  start;
    uint8_t  seq;
    uint8_t  flags;
    int16_t  errX;
    int16_t  errY;
    uint16_t area10;
    uint16_t ratio;
    uint16_t distMm;
    uint8_t  crc;
  } VisPacketRaw;

  static uint8_t visCrc8(const VisPacketRaw &p) {
    const uint8_t *b = (const uint8_t *)&p;
    uint8_t crc = 0;
    for (size_t i = 0; i < sizeof(VisPacketRaw) - 1; i++) {
      crc ^= b[i];
      for (int bit = 0; bit < 8; bit++) {
        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
      }
    }
    return crc;
  }
#endif

// ---- latest values from the camera ----
bool camFound = false;
int  camEx = 0, camEy = 0;          // offset from grasp point (px in binary mode, permille in text mode)
int  camArea = 0;                   // percent x 10
int  camRatio = 0;                  // percent of grasp size (100 = at grasp distance)
int  camSeq = 0;
bool camLocked = false;
unsigned long camLastMsgTime = 0;
unsigned long camLastSeenTime = 0;
bool camNewMsg = false;

int camLockStable = 0;
int  camDistMm = 0;                 // lens-to-target distance from the camera's calibrated geometry (0 = unknown)
bool camGeoValid = false;           // true when the camera is calibrated and its ratio/errors use the gripper geometry
uint32_t camLinesOk = 0, camLinesBad = 0, camLinesMissed = 0;

// ---- idle base-centering state ----
float camBaseTarget = CAM_DEFAULT_BASE_DEG;
bool camPrevActive = false;
bool camCentered = false;
int  camCenterCount = 0;
bool camSeenLogged = false;
unsigned long camLastLogTime = 0;

// ---- line / packet assembly ----
char camLine[64];
uint8_t camLineLen = 0;
bool camLineActive = false;
uint8_t visRing[sizeof(VisPacketRaw)];
uint8_t visRingCount = 0;

void camUartBegin() {
  CAM_SERIAL.begin(CAM_UART_BAUD, SERIAL_8N1, CAM_UART_RX_PIN, CAM_UART_TX_PIN);
}

bool camFresh(unsigned long now) {
  return camFound && (now - camLastMsgTime <= CAM_DATA_TIMEOUT_MS);
}

float camBaseStepFromEx(int ex) {
  return constrain(CAM_KP_DEG_PER_PERMILLE * (float)ex,
                   -CAM_MAX_MSG_STEP_DEG, CAM_MAX_MSG_STEP_DEG) * (float)CAM_BASE_DIR;
}

static void recordCamSample(bool found, int ex, int ey, int area10, int seq, bool locked, int ratioPct, bool hasSeq) {
  static int lastSq = -1;
  if (hasSeq) {
    if (lastSq >= 0) camLinesMissed += (uint8_t)(seq - lastSq - 1);
    lastSq = seq;
  }

  camFound = found;
  camEx = ex;
  camEy = ey;
  camArea = area10;
  camSeq = seq;
  camLocked = locked;
  camRatio = ratioPct;
  camLastMsgTime = millis();
  if (camFound) camLastSeenTime = camLastMsgTime;
  camNewMsg = true;
  camLinesOk++;

  if (camFound && camLocked) {
    if (camLockStable < 250) camLockStable++;
  } else {
    camLockStable = 0;
  }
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
  if (n < 7) { lk = 0; rt = 0; }

  int estRatio = (rt > 0) ? rt : ((ap * 100) / 80);
  recordCamSample(f != 0, ex, ey, ap, sq, lk != 0, estRatio, n >= 7);
}

static void tryConsumeBinaryPacket() {
  if (visRingCount < sizeof(VisPacketRaw)) return;
  VisPacketRaw pkt;
  memcpy(&pkt, visRing, sizeof(VisPacketRaw));
  if (pkt.start == VIS_START && visCrc8(pkt) == pkt.crc) {
    bool trk = (pkt.flags & VIS_FLAG_TRACKED) != 0;
    bool lck = (pkt.flags & VIS_FLAG_LOCKED) != 0;
    camDistMm   = (int)pkt.distMm;
    camGeoValid = (pkt.flags & VIS_FLAG_GEO) != 0;
    int estRatio = (int)pkt.ratio;      // the camera computes the real ratio now (no more guessing 8%)
    recordCamSample(trk, (int)pkt.errX, (int)pkt.errY, (int)pkt.area10, (int)pkt.seq, lck, estRatio, true);
    visRingCount = 0;
  } else {
    memmove(visRing, visRing + 1, sizeof(VisPacketRaw) - 1);
    visRingCount--;
  }
}

void pollCamUart() {
  while (CAM_SERIAL.available() > 0) {
    uint8_t rawByte = (uint8_t)CAM_SERIAL.read();
    char c = (char)rawByte;

    if (!camLineActive && c == '$' && visRingCount == 0) {   // text line only at a packet boundary
      camLineLen = 0;
      camLineActive = true;
    } else if (camLineActive) {
      if (c == '\n' || c == '\r') {
        camLine[camLineLen] = '\0';
        camLineActive = false;
        camParseLine();
      } else if (camLineLen < sizeof(camLine) - 1) {
        camLine[camLineLen++] = c;
      } else {
        camLineActive = false;
      }
    } else {
      if (visRingCount == 0 && rawByte != VIS_START) continue;
      visRing[visRingCount++] = rawByte;
      tryConsumeBinaryPacket();
    }
  }

  unsigned long nowMs = millis();
  if (nowMs - camLastMsgTime > CAM_DATA_TIMEOUT_MS) camLockStable = 0;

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

  baseHomeDeg = angleBase;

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