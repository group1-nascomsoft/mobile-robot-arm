#pragma once
/*
  auto_mode.h  -  Button A = AUTO mode: find a red object, drive up to it.

    A_POSE     arm moves smoothly to the scan pose (shoulder/wrist level, gripper open)
    A_SWEEP    base sweeps left <-> right (X scan), car stands still
    A_TILT     elbow tilts the camera to the next level (Y scan)
    A_SPIN     a full raster found nothing: car spins a little, elbow goes back to level 0
    A_ADVANCE  (optional, off by default) car drives forward a little
    A_TRACK    red seen: base keeps it centred sideways, elbow keeps it centred up/down,
               car turns until the base points straight ahead, then drives forward
    A_ARRIVED  target reached AUTO_STOP_RATIO of its grasp size: car stopped, arm holds

  Button A off, E-stop, or link loss stops everything. The camera must be alive or the car will not move.
*/
#include "robot_state.h"
#include "pca9685.h"
#include "drive.h"
#include "camera_link.h"

enum AutoState { A_POSE, A_SWEEP, A_TILT, A_SPIN, A_ADVANCE, A_TRACK, A_ARRIVED };
AutoState autoState = A_POSE;

static int   autoScanDir = 1;                 // +1: base sweeps up to MAX, -1: down to MIN
static uint8_t autoLevel = 0;
static int   autoSpinCount = 0;
static int   autoSeenCount = 0;
static uint32_t autoLastOk = 0;
static bool  autoTurning = false;
static bool  autoWasActive = false;
static float autoBaseTarget = 90.0f, autoElbowTarget = 45.0f;
static unsigned long autoStallStart = 0;
static unsigned long autoStateStart = 0, autoLostStart = 0, autoLogTime = 0, autoCamWarnTime = 0;

static float autoPoseBase = AUTO_SCAN_BASE_MIN;   // nearer sweep end, chosen when AUTO starts

static float autoLevelElbow(uint8_t lvl) { return AUTO_SCAN_ELBOW_LOW + lvl * AUTO_SCAN_ELBOW_STEP; }

static void autoSetState(AutoState s, unsigned long now, const char *msg) {
  autoState = s;
  autoStateStart = now;
  if (msg) logPrint(msg);
}

static bool autoCamAlive(unsigned long now) {
  return camLastMsgTime != 0 && (now - camLastMsgTime) <= AUTO_CAM_LINK_MS;
}

// Count fresh camera updates that show the target (resets as soon as one does not)
static bool autoUpdateSeen(unsigned long now) {
  bool newSample = (camLinesOk != autoLastOk);
  autoLastOk = camLinesOk;
  if (newSample) {
    if (camFound && camRatio >= AUTO_MIN_RATIO) autoSeenCount++; else autoSeenCount = 0;
  }
  if (!camFresh(now)) autoSeenCount = 0;
  return newSample;
}

// Called when Button A is released, E-stop, or link lost: stop and give the manual controls the current pose
void autoModeStop() {
  if (autoWasActive) {
    stopMotors();
    syncManualTargetsToAngles();
    logPrint("[AUTO] OFF - car stopped, arm holds position.\n");
  }
  autoWasActive = false;
  autoState = A_POSE;
  autoTurning = false;
  autoSeenCount = 0;
}

void runAutoMode(unsigned long now) {
  if (!autoWasActive) {
    autoWasActive = true;
    autoPoseBase = (fabsf(angleBase - AUTO_SCAN_BASE_MIN) <= fabsf(angleBase - AUTO_SCAN_BASE_MAX))
                   ? AUTO_SCAN_BASE_MIN : AUTO_SCAN_BASE_MAX;
    autoScanDir = (autoPoseBase == AUTO_SCAN_BASE_MIN) ? 1 : -1;
    autoLevel = 0;
    autoSpinCount = 0;
    autoSeenCount = 0;
    autoLastOk = camLinesOk;
    autoLostStart = 0;
    autoStallStart = 0;
    autoTurning = false;
    autoSetState(A_POSE, now, "\n[AUTO] ON - moving arm to scan pose...\n");
  }

  bool newSample = autoUpdateSeen(now);
  bool seenOk = (autoSeenCount >= AUTO_SEEN_MSGS);
  bool camAlive = autoCamAlive(now);

  switch (autoState) {

    case A_POSE: {
      stopMotors();
      angleBase     = approachAngle(angleBase,     autoPoseBase,            SMOOTH_ALIGN_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, PICK_ALIGN_SHOULDER,     SMOOTH_ALIGN_STEP_DEG);
      angleElbow    = approachAngle(angleElbow,    autoLevelElbow(0),       SMOOTH_ALIGN_STEP_DEG);
      angleWristP   = approachAngle(angleWristP,   AUTO_SCAN_WRIST_P,       SMOOTH_ALIGN_STEP_DEG * 1.3f);
      angleWristR   = approachAngle(angleWristR,   READY_WRIST_R_DEG,       SMOOTH_ALIGN_STEP_DEG);
      angleGripper  = approachAngle(angleGripper,  GRIPPER_OPEN_ANGLE,      SMOOTH_GRIPPER_STEP_DEG);
      updateAllServosPCA();
      if (angleBase == autoPoseBase && angleShoulder == PICK_ALIGN_SHOULDER &&
          angleElbow == autoLevelElbow(0) && fabsf(angleWristP - AUTO_SCAN_WRIST_P) < 0.1f &&
          angleWristR == READY_WRIST_R_DEG && angleGripper == GRIPPER_OPEN_ANGLE) {
        autoScanDir = (autoPoseBase == AUTO_SCAN_BASE_MIN) ? 1 : -1;
        autoLevel = 0;
        autoSeenCount = 0;
        autoSetState(A_SWEEP, now, "[AUTO] Scanning (base sweep + elbow levels)...\n");
      }
      break;
    }

    case A_SWEEP: {
      stopMotors();
      if (seenOk) {
        autoBaseTarget  = angleBase;
        autoElbowTarget = angleElbow;
        autoLostStart = 0;
        autoTurning = false;
        autoStallStart = 0;
        autoSetState(A_TRACK, now, "[AUTO] Red object found! Tracking...\n");
        break;
      }
      float limit = (autoScanDir > 0) ? AUTO_SCAN_BASE_MAX : AUTO_SCAN_BASE_MIN;
      angleBase = approachAngle(angleBase, limit, AUTO_SCAN_BASE_STEP_DEG);
      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      if (angleBase == limit) {
        if ((uint8_t)(autoLevel + 1) < AUTO_SCAN_LEVELS) {
          autoLevel++;
          autoScanDir = -autoScanDir;
          autoSetState(A_TILT, now, NULL);
        } else {
          autoSetState(A_SPIN, now, "[AUTO] Nothing in this view. Turning the car to look elsewhere...\n");
        }
      }
      break;
    }

    case A_TILT: {
      stopMotors();
      if (seenOk) {
        autoBaseTarget  = angleBase;
        autoElbowTarget = angleElbow;
        autoLostStart = 0;
        autoTurning = false;
        autoStallStart = 0;
        autoSetState(A_TRACK, now, "[AUTO] Red object found! Tracking...\n");
        break;
      }
      angleElbow = approachAngle(angleElbow, autoLevelElbow(autoLevel), AUTO_SCAN_TILT_STEP_DEG);
      pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
      if (angleElbow == autoLevelElbow(autoLevel)) autoSetState(A_SWEEP, now, NULL);
      break;
    }

    case A_SPIN: {
      angleElbow = approachAngle(angleElbow, autoLevelElbow(0), AUTO_SCAN_TILT_STEP_DEG);
      pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
      if (!camAlive) {                                   // camera dead: never move the car blind
        stopMotors();
        if (now - autoCamWarnTime > 3000) {
          autoCamWarnTime = now;
          logPrint("[AUTO] Camera not responding - car will not spin. Check camera power and the UART wire.\n");
        }
        autoStateStart = now;
        break;
      }
      driveWheels(AUTO_SPIN_PWM, -AUTO_SPIN_PWM);       // spin right, for AUTO_SPIN_MS only
      if (now - autoStateStart >= AUTO_SPIN_MS) {
        stopMotors();
        autoSpinCount++;
        autoLevel = 0;                                   // the elbow finishes returning to level 0 in A_TILT
        autoScanDir = -autoScanDir;
        autoSeenCount = 0;
        if (AUTO_ADVANCE_MS > 0 && (autoSpinCount % AUTO_SPINS_PER_ADVANCE) == 0) {
          autoSetState(A_ADVANCE, now, "[AUTO] Moving forward a little...\n");
        } else {
          autoSetState(A_TILT, now, "[AUTO] Scanning again...\n");
        }
      }
      break;
    }

    case A_ADVANCE: {
      if (!camAlive) { stopMotors(); autoStateStart = now; break; }
      driveWheels(AUTO_ADVANCE_PWM, AUTO_ADVANCE_PWM);
      if (now - autoStateStart >= AUTO_ADVANCE_MS) {
        stopMotors();
        autoSeenCount = 0;
        autoSetState(A_TILT, now, "[AUTO] Scanning again...\n");
      }
      break;
    }

    case A_TRACK:
    case A_ARRIVED: {
      bool seen = camFresh(now) && camFound && camRatio >= AUTO_MIN_RATIO;

      if (!seen) {
        stopMotors();
        if (autoState == A_TRACK) {                       // lost: stand still, give it a moment, then scan again
          if (autoLostStart == 0) autoLostStart = now;
          if (now - autoLostStart >= AUTO_LOST_MS) {
            autoSetState(A_POSE, now, "[AUTO] Red object lost. Going back to scanning...\n");
          }
        }
        break;
      }
      autoLostStart = 0;

      if (autoState == A_ARRIVED) {
        stopMotors();
        if (camRatio < AUTO_RESUME_RATIO) {
          autoTurning = false;
          autoBaseTarget = angleBase;
          autoElbowTarget = angleElbow;
          autoSetState(A_TRACK, now, "[AUTO] Target moved away. Following it again...\n");
        }
        break;
      }

      // ---- arm keeps the object centred in the image ----
      if (newSample) {
        if (abs(camEx) > AUTO_CENTER_PX) {
          autoBaseTarget = constrain(angleBase + camBaseStepFromEx(camEx), AUTO_TRACK_BASE_MIN_DEG, AUTO_TRACK_BASE_MAX_DEG);
        } else {
          autoBaseTarget = angleBase;
        }
#if AUTO_ELBOW_TRACK
        if (abs(camEy) > AUTO_CENTER_PX) {
          float step = constrain(CAM_KP_DEG_PER_PERMILLE * (float)camEy, -CAM_MAX_MSG_STEP_DEG, CAM_MAX_MSG_STEP_DEG) * (float)AUTO_ELBOW_DIR;
          autoElbowTarget = constrain(angleElbow + step, AUTO_ELBOW_MIN_DEG, AUTO_ELBOW_MAX_DEG);
        } else {
          autoElbowTarget = angleElbow;
        }
#endif
      }
      angleBase  = approachAngle(angleBase,  autoBaseTarget,  CAM_TRACK_STEP_DEG);
      angleElbow = approachAngle(angleElbow, autoElbowTarget, CAM_TRACK_STEP_DEG);
      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);

      // ---- arrived? ----
      if (camRatio >= AUTO_STOP_RATIO) {
        stopMotors();
        autoSetState(A_ARRIVED, now, "[AUTO] Reached the red object. Car stopped.\n");
        break;
      }

      // ---- car follows where the base is pointing ----
      float turnErr = (angleBase - CAM_DEFAULT_BASE_DEG) * (float)CAM_BASE_DIR;   // + = object on the right
      float absErr  = fabsf(turnErr);
      if (absErr > AUTO_FWD_ALIGN_DEG) autoTurning = true;
      else if (absErr < AUTO_TURN_DEADBAND_DEG) autoTurning = false;

      // The car normally moves only while the object is roughly centred, so it never outruns the base/elbow.
      // BUT if the base (or elbow) has run out of travel it can never centre the object by itself:
      // then the car must turn (or drive) anyway, otherwise everything waits forever.
      bool baseAtLimit  = (angleBase <= AUTO_TRACK_BASE_MIN_DEG + 1.0f) || (angleBase >= AUTO_TRACK_BASE_MAX_DEG - 1.0f);
      bool elbowAtLimit = (angleElbow <= AUTO_ELBOW_MIN_DEG + 1.0f)     || (angleElbow >= AUTO_ELBOW_MAX_DEG - 1.0f);
      bool exOk = (abs(camEx) <= AUTO_MOVE_EX_PX) || baseAtLimit;
      bool eyOk = (abs(camEy) <= AUTO_MOVE_EY_PX) || elbowAtLimit;

      int fwd = 0, turn = 0;
      bool move = false;
      if (autoTurning) {
        if (exOk) {
          turn = constrain(AUTO_TURN_MIN_PWM + (int)((absErr - AUTO_TURN_DEADBAND_DEG) * AUTO_TURN_KP),
                           AUTO_TURN_MIN_PWM, AUTO_TURN_MAX_PWM);
          if (turnErr < 0) turn = -turn;
          move = true;
        }
      } else if (abs(camEx) <= AUTO_MOVE_EX_PX && eyOk) {
        fwd  = AUTO_APPROACH_PWM;
        turn = (int)(turnErr * AUTO_TURN_KP_FWD);
        move = true;
      }

      if (move) {
        autoStallStart = 0;
      } else {
        stopMotors();
        if (autoStallStart == 0) autoStallStart = now;
        if (now - autoStallStart >= AUTO_TRACK_STALL_MS) {
          autoStallStart = 0;
          autoSetState(A_POSE, now, "[AUTO] Cannot centre the target. Scanning again...\n");
        }
        break;
      }
      driveWheels(fwd + turn, fwd - turn);
      break;
    }
  }

  syncManualTargetsToAngles();

  if (now - autoLogTime >= 1000) {
    autoLogTime = now;
    static const char *names[] = {"POSE", "SWEEP", "TILT", "SPIN", "ADVANCE", "TRACK", "ARRIVED"};
    char buf[170];
    snprintf(buf, sizeof(buf), "[AUTO] %-7s base:%.0f elbow:%.0f seen:%d ex:%d ey:%d ratio:%d%% dist:%dmm L:%d R:%d\n",
             names[autoState], angleBase, angleElbow, autoSeenCount, camEx, camEy, camRatio, camDistMm,
             currentLeftPWM, currentRightPWM);
    logPrint(buf);
  }
}
