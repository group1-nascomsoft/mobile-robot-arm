#pragma once
/*
  macros.h  -  safe wake, vision-guided pick-up, liquid pour, E-stop.

  Changes from the friend's version:
    * A and B work in ARM mode only, and the wheels are stopped whenever a macro runs.
    * The arm wakes (safe wake sequence) before ANY arm movement, including right-stick use in drive mode.
    * PICK_LOWER is "stop and look": move a little, stand still, read a fresh camera line, decide.
      The gripper closes only after several fresh "locked" lines in a row (not a single pin reading).
    * The base returns to baseHomeDeg (a variable), not through a redefined constant.
    * abortMacroHold() lets the main loop stop a macro safely when the controller link drops.
  The tuned motion constants and the order of the motions are unchanged.
*/
#include "robot_state.h"
#include "pca9685.h"
#include "drive.h"
#include "camera_link.h"

void pickRetreat(const char *why, unsigned long now) {
  logPrint(why);
  timeoutStartTime = now;
  currentMacroState = PICK_TIMEOUT_WAIT;
}

// Used when the controller link drops: stop whatever the macro was doing and hold the current pose.
void abortMacroHold() {
  if (currentMacroState != IDLE) {
    logPrint("[SAFETY] Controller link lost: macro aborted, holding position.\n");
    currentMacroState = IDLE;
    syncManualTargetsToAngles();
  }
}

void handleMacros(bool modeArm, bool btnA, bool btnB, bool btnC, bool armRequested, unsigned long now) {
  if (btnC) {
    currentMacroState = E_STOPPED;
    stopMotors();
    prevBtnA = btnA;
    prevBtnB = btnB;
    return;
  } else if (currentMacroState == E_STOPPED) {
    currentMacroState = IDLE;
    syncManualTargetsToAngles();
  }

  bool triggerA = (btnA && !prevBtnA);
  bool triggerB = (btnB && !prevBtnB);
  prevBtnA = btnA;
  prevBtnB = btnB;

  if (!modeArm && (triggerA || triggerB)) {
    logPrint("[MACRO] Buttons A and B work in ARM mode only.\n");
    triggerA = false;
    triggerB = false;
  }

  // The arm always wakes through the safe sequence first, whatever asked for it
  if (!armEngaged && (modeArm || armRequested)) {
    armEngaged = true;
    angleBase     = baseHomeDeg;
    angleShoulder = WAKE_NEUTRAL_SHOULDER;
    angleElbow    = WAKE_NEUTRAL_ELBOW;
    angleWristP   = WAKE_NEUTRAL_WRIST_P;
    angleWristR   = READY_WRIST_R_DEG;
    angleGripper  = GRIPPER_REST_ANGLE;
    syncManualTargetsToAngles();
    updateAllServosPCA(true);

    wakeStartTime = now;
    currentMacroState = SAFE_WAKE_HOLD_UPRIGHT;
    logPrint("\n[SAFE WAKE] Engaging upright neutral stance...\n");
    return;
  }

  switch (currentMacroState) {
    case SAFE_WAKE_HOLD_UPRIGHT:
      if (now - wakeStartTime >= 400) {
        logPrint("[SAFE WAKE] Gliding smoothly to resting posture...\n");
        currentMacroState = SAFE_WAKE_GLIDE_REST;
      }
      break;

    case SAFE_WAKE_GLIDE_REST:
      angleShoulder = approachAngle(angleShoulder, READY_SHOULDER_DEG, SMOOTH_WAKE_STEP_DEG);
      angleElbow    = approachAngle(angleElbow, READY_ELBOW_DEG, SMOOTH_WAKE_STEP_DEG * 0.30f);
      angleWristP   = approachAngle(angleWristP, READY_WRIST_P_DEG, SMOOTH_WAKE_STEP_DEG * 0.80f);
      syncManualTargetsToAngles();
      updateAllServosPCA();

      if (angleShoulder == READY_SHOULDER_DEG && angleElbow == READY_ELBOW_DEG &&
          angleWristP == READY_WRIST_P_DEG) {
        logPrint("[SAFE WAKE COMPLETE] Arm at resting posture.\n");
        currentMacroState = IDLE;
      }
      break;

    case IDLE:
      if (triggerA) {
        stopMotors();
        logPrint("\n[MACRO A] Extending & leveling gripper horizontally for pickup...\n");
        currentMacroState = PICK_ALIGN;
      } else if (triggerB) {
        stopMotors();
        logPrint("\n[MACRO B] Starting liquid pour...\n");
        currentMacroState = POUR_TILT_DOWN;
      }
      break;

    case PICK_ALIGN: {
      float targetWristPitch = computeHorizontalWristP(PICK_ALIGN_SHOULDER, PICK_ALIGN_ELBOW);
      angleBase     = approachAngle(angleBase, baseHomeDeg, SMOOTH_ALIGN_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, PICK_ALIGN_SHOULDER, SMOOTH_ALIGN_STEP_DEG);
      angleElbow    = approachAngle(angleElbow, PICK_ALIGN_ELBOW, SMOOTH_ALIGN_STEP_DEG);
      angleWristP   = approachAngle(angleWristP, targetWristPitch, SMOOTH_ALIGN_STEP_DEG * 1.3f);
      angleWristR   = approachAngle(angleWristR, READY_WRIST_R_DEG, SMOOTH_ALIGN_STEP_DEG);
      angleGripper  = approachAngle(angleGripper, GRIPPER_OPEN_ANGLE, SMOOTH_GRIPPER_STEP_DEG);
      syncManualTargetsToAngles();
      updateAllServosPCA();

      if (angleBase == baseHomeDeg && angleShoulder == PICK_ALIGN_SHOULDER &&
          angleElbow == PICK_ALIGN_ELBOW && fabsf(angleWristP - targetWristPitch) < 0.1f &&
          angleWristR == READY_WRIST_R_DEG && angleGripper == GRIPPER_OPEN_ANGLE) {
        logPrint("[MACRO A] Lowering in small steps, looking after each one...\n");
        lowerPhase = LOWER_LOOK;                 // start by looking, before moving down
        lowerPhaseStart = now;
        lowerLostStart = 0;
        lowerStallStart = 0;
        lowerMoveDown = false;
        lowerBaseTrim = false;
        currentMacroState = PICK_LOWER;
      }
      break;
    }

    case PICK_LOWER: {
      if (lowerPhase == LOWER_MOVE) {
        // ---- MOVE: a short burst, then stand still ----
        if (lowerMoveDown) {
          angleShoulder = approachAngle(angleShoulder, PICK_LOW_SHOULDER, SMOOTH_LOWER_STEP_DEG);
          angleElbow    = approachAngle(angleElbow, PICK_LOW_ELBOW, SMOOTH_LOWER_STEP_DEG * 0.80f);
          angleWristP   = computeHorizontalWristP(angleShoulder, angleElbow);
          pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
          pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
          pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);
        }
        if (lowerBaseTrim) {
          angleBase = approachAngle(angleBase, lowerBaseTarget, CAM_TRACK_STEP_DEG);
          pcaSetServoAngle(CH_SERVO_BASE, angleBase);
        }
        syncManualTargetsToAngles();

        if (lowerMoveDown && angleShoulder == PICK_LOW_SHOULDER && angleElbow == PICK_LOW_ELBOW) {
          pickRetreat("[MACRO A TIMEOUT] Reached the bottom without a lock. Lifting to rest...\n", now);
          break;
        }
        if (now - lowerPhaseStart >= PICK_BURST_MS) {
          lowerPhase = LOWER_LOOK;
          lowerPhaseStart = now;
        }
      } else {
        // ---- LOOK: stand still, wait for a camera line that arrived after the motion stopped ----
        bool seenAfterStop = camFresh(now) && (camLastMsgTime >= lowerPhaseStart + CAM_SETTLE_MS);

        if (!seenAfterStop) {
          if (now - lowerPhaseStart >= PICK_LOOK_MAX_MS) {       // this look found nothing usable
            if (lowerLostStart == 0) lowerLostStart = now;
            if (now - lowerLostStart >= PICK_LOST_RETREAT_MS) {
              pickRetreat("[MACRO A] Target not seen. Lifting to rest...\n", now);
              break;
            }
            lowerPhaseStart = now;                               // look again, standing still
          }
          break;
        }
        if (now - lowerPhaseStart < PICK_LOOK_MIN_MS) break;     // stand still a little longer

        lowerLostStart = 0;

        // 1. Locked for several fresh lines in a row AND the target looks at least CAM_STOP_RATIO % of its
        //    grasp size? Then close the gripper. (The camera's own size window is wider than this, so the
        //    size check here stops the gripper closing while the target is still too far away.)
        if (camLockStable >= CAM_LOCK_MSGS && camRatio >= CAM_STOP_RATIO) {
          logPrint("[CAM] Target locked at the grasp point! Clamping smoothly to 86 deg...\n");
          baseHomeDeg = angleBase;                               // keep the trimmed base angle while carrying
          pourStartTime = now;
          currentMacroState = PICK_GRAB;
          break;
        }

        // 2. Otherwise decide the next burst: trim sideways and/or keep descending
        bool needTrim    = (abs(camEx) > CAM_CENTER_ENTER);
        bool sizeReached = (camRatio >= CAM_STOP_RATIO);
        lowerMoveDown = !sizeReached;
        lowerBaseTrim = needTrim;
        if (needTrim) {
          lowerBaseTarget = constrain(angleBase + camBaseStepFromEx(camEx), CAM_BASE_MIN_DEG, CAM_BASE_MAX_DEG);
        }

        if (!lowerMoveDown && !lowerBaseTrim) {
          // big enough and centred sideways, but the camera does not say locked (for example the height is off)
          if (lowerStallStart == 0) lowerStallStart = now;
          if (now - lowerStallStart >= PICK_STALL_MS) {
            pickRetreat("[MACRO A] Target in view but never locked. Lifting to rest...\n", now);
            break;
          }
          lowerPhaseStart = now;                                 // nothing to correct: keep looking
          break;
        }
        lowerStallStart = 0;
        lowerPhase = LOWER_MOVE;
        lowerPhaseStart = now;
      }
      break;
    }

    case PICK_TIMEOUT_WAIT:
      if (now - timeoutStartTime >= PICK_TIMEOUT_HOLD_TIME_MS) {
        currentMacroState = PICK_TIMEOUT_ELBOW;
      }
      break;

    case PICK_GRAB:
      if (angleGripper != GRIPPER_CLOSED_ANGLE) {
        angleGripper = approachAngle(angleGripper, GRIPPER_CLOSED_ANGLE, SMOOTH_GRIPPER_STEP_DEG);
        targetGripper = angleGripper;
        pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);
        pourStartTime = now;
      } else if (now - pourStartTime >= PICK_GRAB_HOLD_TIME_MS) {
        logPrint("[MACRO A] Stage 1 Lift: Raising Elbow smoothly...\n");
        currentMacroState = PICK_LIFT_ELBOW;
      }
      break;

    case PICK_LIFT_ELBOW:
      angleElbow  = approachAngle(angleElbow, POUR_READY_ELBOW, SMOOTH_LIFT_STEP_DEG);
      angleWristP = computeHorizontalWristP(angleShoulder, angleElbow);
      syncManualTargetsToAngles();
      pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
      pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);

      if (angleElbow == POUR_READY_ELBOW) {
        logPrint("[MACRO A] Stage 2 Lift: Raising Shoulder smoothly...\n");
        currentMacroState = PICK_LIFT_SHOULDER;
      }
      break;

    case PICK_LIFT_SHOULDER:
      angleBase     = approachAngle(angleBase, baseHomeDeg, SMOOTH_LIFT_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, POUR_READY_SHOULDER, SMOOTH_LIFT_STEP_DEG);
      angleWristP   = computeHorizontalWristP(angleShoulder, angleElbow);
      angleWristR   = approachAngle(angleWristR, READY_WRIST_R_DEG, SMOOTH_LIFT_STEP_DEG);
      syncManualTargetsToAngles();

      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
      pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);

      if (angleShoulder == POUR_READY_SHOULDER && angleBase == baseHomeDeg) {
        logPrint("[MACRO A COMPLETE] Beaker held level at POUR-READY height!\n");
        currentMacroState = IDLE;
      }
      break;

    case PICK_TIMEOUT_ELBOW:
      angleElbow   = approachAngle(angleElbow, READY_ELBOW_DEG, SMOOTH_LIFT_STEP_DEG);
      angleWristP  = computeHorizontalWristP(angleShoulder, angleElbow);
      angleGripper = approachAngle(angleGripper, GRIPPER_REST_ANGLE, SMOOTH_GRIPPER_STEP_DEG);
      syncManualTargetsToAngles();
      pcaSetServoAngle(CH_SERVO_ELBOW, angleElbow);
      pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);
      pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);

      if (angleElbow == READY_ELBOW_DEG) {
        currentMacroState = PICK_TIMEOUT_SHOULDER;
      }
      break;

    case PICK_TIMEOUT_SHOULDER:
      angleBase     = approachAngle(angleBase, baseHomeDeg, SMOOTH_LIFT_STEP_DEG);
      angleShoulder = approachAngle(angleShoulder, READY_SHOULDER_DEG, SMOOTH_LIFT_STEP_DEG);
      angleWristP   = computeHorizontalWristP(angleShoulder, angleElbow);
      angleGripper  = approachAngle(angleGripper, GRIPPER_REST_ANGLE, SMOOTH_GRIPPER_STEP_DEG);
      syncManualTargetsToAngles();
      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      pcaSetServoAngle(CH_SERVO_SHOULDER, angleShoulder);
      pcaSetServoAngle(CH_SERVO_WRIST_P, angleWristP);
      pcaSetServoAngle(CH_SERVO_GRIPPER, angleGripper);

      if (angleShoulder == READY_SHOULDER_DEG && angleBase == baseHomeDeg &&
          angleGripper == GRIPPER_REST_ANGLE) {
        currentMacroState = IDLE;
      }
      break;

    case POUR_TILT_DOWN:
      angleWristR = approachAngle(angleWristR, POUR_TARGET_ANGLE, SMOOTH_POUR_STEP_DEG);
      targetWristR = angleWristR;
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
      if (angleWristR == POUR_TARGET_ANGLE) {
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
      targetWristR = angleWristR;
      pcaSetServoAngle(CH_SERVO_WRIST_R, angleWristR);
      if (angleWristR == READY_WRIST_R_DEG) {
        currentMacroState = IDLE;
      }
      break;

    case E_STOPPED:
      break;
  }
}
