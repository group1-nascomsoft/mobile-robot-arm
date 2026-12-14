#pragma once
/*
  macros.h  -  safe wake, AUTO MODE (Button A), manual pour (Button B), E-stop.

  The robot starts in MANUAL. The camera never moves anything by itself.

  AUTO MODE, started with Button A (arm mode only, sticks centred, camera alive):
      PICK_ALIGN   level the gripper, open it (existing tuned pose)
      AUTO_SEARCH  sweep the base between SEARCH_MIN_DEG and SEARCH_MAX_DEG until the red target is seen
                   (skipped if the target is already in view)
      AUTO_CENTER  turn the base until the target is centred on the gripper mouth
      PICK_LOWER   "stop and look": move a little, stand still, read a fresh camera line, decide
      PICK_GRAB    close the gripper, only after several fresh "locked" lines at closing depth
      PICK_LIFT_*  lift to the level pour-ready pose, then hand control back to MANUAL
      PICK_TIMEOUT_*  if anything fails: lift back to rest and hand control back to MANUAL
  Cancel at any time: press A again, move any stick, flip to drive mode, or press C (E-stop).

  Other rules built in: wheels stop whenever a macro runs, the arm wakes through the safe sequence
  before ANY arm movement, and abortMacroHold() lets the main loop stop a macro if the controller link drops.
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

bool targetWithinArmReach() {
  if (camCalibrated()) {
    return camDz <= AUTO_DRIVE_STOP_DZ_MM;
  }
  return (camArea >= AUTO_DRIVE_STOP_AREA) || (camRatio >= 75);
}

bool autoDrivePivoting = false;      // true while the chassis is pivoting on the spot (AUTO_DRIVE hysteresis)

// Restart the base sweep from wherever the base is now: full budget of legs, nearer limit first
void resetSearchSweep() {
  searchLegs = 0;
  searchDir = ((angleBase - SEARCH_MIN_DEG) <= (SEARCH_MAX_DEG - angleBase)) ? -1 : 1;
}

void startAutoDrive(unsigned long now) {
  autoDriveLostStart = 0;
  autoDrivePivoting = false;
  // Gently return base toward centre (90 deg) while steering with the chassis
  currentMacroState = AUTO_DRIVE;
}

// Start centring the base on the target
void startCenter(unsigned long now) {
  autoCenterStart = now;
  autoLostStart = 0;
  autoSeenMsgs = camLinesOk;
  autoCenterCount = 0;
  autoCentered = false;
  autoBaseTarget = angleBase;
  currentMacroState = AUTO_CENTER;
}

// Start the stop-and-look descent (looks first, before moving down)
void startLower(unsigned long now) {
  lowerPhase = LOWER_LOOK;
  lowerPhaseStart = now;
  lowerLostStart = 0;
  lowerStallStart = 0;
  lowerMoveDown = false;
  lowerBaseTrim = false;
  currentMacroState = PICK_LOWER;
}

void handleMacros(bool modeArm, bool btnA, bool btnB, bool btnC, bool armRequested, bool stickActive, unsigned long now) {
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

  // ---- Cancel auto mode: A again, any stick, or leaving arm mode. Manual resumes, the arm holds its pose. ----
  if (isAutoState(currentMacroState) && (triggerA || stickActive || !modeArm)) {
    char buf[96];
    snprintf(buf, sizeof(buf), "[AUTO] Cancelled (%s). Manual control, holding position.\n",
             triggerA ? "Button A pressed" : (!modeArm ? "mode switched" : "stick moved"));
    logPrint(buf);
    currentMacroState = IDLE;
    syncManualTargetsToAngles();
    return;
  }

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
        if (!camLinkAlive(now)) {
          logPrint("[AUTO] Camera not responding. Auto mode not started.\n");
        } else if (stickActive) {
          logPrint("[AUTO] Centre the sticks, then press A.\n");
        } else {
          stopMotors();
          baseHomeDeg = angleBase;                   // the base returns here if auto mode gives up
          autoStartTime = now;
          logPrint("\n[AUTO] Started. Levelling the gripper, then searching for the red target...\n");
          currentMacroState = PICK_ALIGN;
        }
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
        resetSearchSweep();                      // sweep to the NEARER limit first, then across to the other one
        if (camFresh(now) && camFoundStreak >= SEARCH_FOUND_MSGS) {
          if (targetWithinArmReach()) {
            logPrint("[AUTO] Target within arm reach. Centring...\n");
            startCenter(now);
          } else {
            logPrint("[AUTO] Target spotted at distance. Driving closer...\n");
            startAutoDrive(now);
          }
        } else {
          logPrint("[AUTO] Level. Searching for the red target...\n");
          currentMacroState = AUTO_SEARCH;       // [FIX] this transition was missing: auto mode stalled in A-LEVEL
        }
      }
      break;
    }

    case AUTO_SEARCH: {
      if (now - autoStartTime > AUTO_TOTAL_TIMEOUT_MS) {
        pickRetreat("[AUTO] Time limit reached. Lifting to rest...\n", now);
        break;
      }
      if (camFresh(now) && camFoundStreak >= SEARCH_FOUND_MSGS) {
        if (targetWithinArmReach()) {
          logPrint("[AUTO] Target within arm reach. Centring...\n");
          startCenter(now);
        } else {
          logPrint("[AUTO] Target spotted at distance. Driving closer...\n");
          startAutoDrive(now);
        }
        break;
      }
      float limit = (searchDir > 0) ? SEARCH_MAX_DEG : SEARCH_MIN_DEG;
      angleBase = approachAngle(angleBase, limit, AUTO_SEARCH_STEP_DEG);
      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      syncManualTargetsToAngles();
      if (angleBase == limit) {                        // reached a sweep limit
        searchLegs++;
        if (searchLegs >= SEARCH_MAX_LEGS) {
          pickRetreat("[AUTO] Target not found anywhere in the sweep. Lifting to rest...\n", now);
          break;
        }
        searchDir = -searchDir;                        // sweep back the other way
      }
      break;
    }
    case AUTO_DRIVE: {
      if (now - autoStartTime > AUTO_TOTAL_TIMEOUT_MS) {
        stopMotors();
        pickRetreat("[AUTO] Time limit reached while driving. Lifting to rest...\n", now);
        break;
      }

      if (!camFresh(now)) {
        // Stop moving immediately if target vanishes so we don't drive blind
        stopMotors();
        if (autoDriveLostStart == 0) autoDriveLostStart = now;
        if (now - autoDriveLostStart >= AUTO_DRIVE_LOST_MS) {
          logPrint("[AUTO] Target lost while driving. Resuming sweep search...\n");
          autoDriveLostStart = 0;
          resetSearchSweep();
          currentMacroState = AUTO_SEARCH;
        }
        break;
      }
      autoDriveLostStart = 0;

      // Check if we have arrived close enough for the arm to take over
      if (targetWithinArmReach()) {
        stopMotors();
        logPrint("[AUTO] Reached target range! Switching to arm centring & pickup...\n");
        startCenter(now);
        break;
      }

      // Smoothly bring the arm base back toward 90 deg so the chassis points straight at the target
      angleBase = approachAngle(angleBase, READY_BASE_DEG, CAM_TRACK_STEP_DEG);
      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      syncManualTargetsToAngles();

      // Combine base offset and camera horizontal error (camEx) to steer the chassis
      float baseOffsetErr = (READY_BASE_DEG - angleBase) * 8.0f;
      float totalErr = (float)camEx + baseOffsetErr;
      // Pivot on the spot when far off-axis (with hysteresis), otherwise drive forward and steer gently.
      // Every non-zero wheel command stays at or above DRIVE_MIN_PWM, otherwise the wheels do not turn.
      int errAbs = abs((int)totalErr);
      if (!autoDrivePivoting && errAbs > AUTO_DRIVE_PIVOT_ENTER) autoDrivePivoting = true;
      if ( autoDrivePivoting && errAbs < AUTO_DRIVE_PIVOT_EXIT)  autoDrivePivoting = false;

      if (autoDrivePivoting) {
        driveChassisPWM(0, (totalErr > 0) ? AUTO_DRIVE_PWM_PIVOT : -AUTO_DRIVE_PWM_PIVOT);
      } else {
        int turnPwm = constrain((int)(totalErr * AUTO_DRIVE_KP_TURN),
                                -AUTO_DRIVE_PWM_TURN_MAX, AUTO_DRIVE_PWM_TURN_MAX);
        driveChassisPWM(AUTO_DRIVE_PWM_FWD, turnPwm);
      }
      break;
    }
    case AUTO_CENTER: {
      if (now - autoStartTime > AUTO_TOTAL_TIMEOUT_MS) {
        pickRetreat("[AUTO] Time limit reached. Lifting to rest...\n", now);
        break;
      }
      if (now - autoCenterStart > AUTO_CENTER_TIMEOUT_MS) {
        pickRetreat("[AUTO] Could not centre on the target. Lifting to rest...\n", now);
        break;
      }
      if (!camFresh(now)) {                            // target not visible right now
        if (autoLostStart == 0) autoLostStart = now;
        if (now - autoLostStart >= PICK_LOST_RETREAT_MS) {
          logPrint("[AUTO] Target lost while centring. Searching again...\n");
          autoLostStart = 0;
          resetSearchSweep();
          currentMacroState = AUTO_SEARCH;
        }
        break;
      }
      autoLostStart = 0;

      if (camLinesOk != autoSeenMsgs) {                // a new camera line since the last look
        autoSeenMsgs = camLinesOk;
        int limit = autoCentered ? CAM_CENTER_EXIT : CAM_CENTER_ENTER;
        if (abs(camEx) <= limit) {
          autoBaseTarget = angleBase;
          if (autoCenterCount < 250) autoCenterCount++;
        } else {
          autoCenterCount = 0;
          autoBaseTarget = constrain(angleBase + camBaseStepFromEx(camEx), CAM_BASE_MIN_DEG, CAM_BASE_MAX_DEG);
        }
        autoCentered = (autoCenterCount >= CAM_CENTER_MSGS);
      }
      angleBase = approachAngle(angleBase, autoBaseTarget, CAM_TRACK_STEP_DEG);
      pcaSetServoAngle(CH_SERVO_BASE, angleBase);
      syncManualTargetsToAngles();

      if (autoCentered) {
        logPrint("[AUTO] Centred. Lowering in small steps, looking after each one...\n");
        baseHomeDeg = angleBase;                       // keep this base angle for the lift and any retreat
        startLower(now);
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
          pickRetreat("[AUTO] Reached the bottom without a lock. Lifting to rest...\n", now);
          break;
        }
        if (now - lowerPhaseStart >= PICK_BURST_MS) {
          lowerPhase = LOWER_LOOK;
          lowerPhaseStart = now;
        }
      } else {
        // ---- LOOK: stand still, wait for a camera line that arrived after the motion stopped ----
        if (now - autoStartTime > AUTO_TOTAL_TIMEOUT_MS) {
          pickRetreat("[AUTO] Time limit reached. Lifting to rest...\n", now);
          break;
        }
        bool seenAfterStop = camFresh(now) && (camLastMsgTime >= lowerPhaseStart + CAM_SETTLE_MS);

        if (!seenAfterStop) {
          if (now - lowerPhaseStart >= PICK_LOOK_MAX_MS) {       // this look found nothing usable
            if (lowerLostStart == 0) lowerLostStart = now;
            if (now - lowerLostStart >= PICK_LOST_RETREAT_MS) {
              pickRetreat("[AUTO] Target not seen. Lifting to rest...\n", now);
              break;
            }
            lowerPhaseStart = now;                               // look again, standing still
          }
          break;
        }
        if (now - lowerPhaseStart < PICK_LOOK_MIN_MS) break;     // stand still a little longer

        lowerLostStart = 0;
        bool closeEnough = camAtClosingDepth();

        // 1. Locked for several fresh lines in a row AND at closing depth? Then close the gripper.
        //    (The camera's own window is wider than the S3's depth check, so the check here stops the
        //    gripper closing while the target is still too far away.)
        if (camLockStable >= CAM_LOCK_MSGS && closeEnough) {
          logPrint("[AUTO] Target locked at the gripper mouth! Clamping smoothly...\n");
          baseHomeDeg = angleBase;                               // keep the trimmed base angle while carrying
          pourStartTime = now;
          currentMacroState = PICK_GRAB;
          break;
        }

        // 2. Otherwise decide the next burst: trim sideways and/or keep descending
        bool needTrim = (abs(camEx) > CAM_CENTER_ENTER);
        lowerMoveDown = !closeEnough;
        lowerBaseTrim = needTrim;
        if (needTrim) {
          lowerBaseTarget = constrain(angleBase + camBaseStepFromEx(camEx), CAM_BASE_MIN_DEG, CAM_BASE_MAX_DEG);
        }

        if (!lowerMoveDown && !lowerBaseTrim) {
          // at closing depth and centred sideways, but the camera does not say locked (for example the height is off)
          if (lowerStallStart == 0) lowerStallStart = now;
          if (now - lowerStallStart >= PICK_STALL_MS) {
            pickRetreat("[AUTO] Target in view but never locked. Lifting to rest...\n", now);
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
        logPrint("[AUTO] Stage 1 Lift: Raising Elbow smoothly...\n");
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
        logPrint("[AUTO] Stage 2 Lift: Raising Shoulder smoothly...\n");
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
        logPrint("[AUTO COMPLETE] Beaker held level at POUR-READY height. MANUAL control.\n");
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
        logPrint("[AUTO] Back at rest. MANUAL control.\n");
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