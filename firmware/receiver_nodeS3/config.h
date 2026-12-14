#pragma once
/*
  config.h  -  every pin and setting for the S3 arm + chassis receiver in one place.
*/
#include <Arduino.h>

// ==================== I2C & PCA9685 DRIVER CONFIGURATION ====================
#define I2C_SDA_PIN        4
#define I2C_SCL_PIN        5
#define I2C_CLOCK_HZ       100000  // 100 kHz gives higher noise immunity near motor/servo wires
#define PCA9685_ADDR       0x40
#define WIFI_FIXED_CHANNEL 1

// PCA9685 channel assignments
#define CH_SERVO_BASE      0   // DOF 1: Base Pan
#define CH_SERVO_SHOULDER  1   // DOF 2: Shoulder Pitch
#define CH_SERVO_ELBOW     2   // DOF 3: Elbow Pitch
#define CH_SERVO_WRIST_P   3   // DOF 4: Wrist Pitch
#define CH_SERVO_WRIST_R   4   // DOF 5: Wrist Roll
#define CH_SERVO_GRIPPER   5   // DOF 6: Gripper Claw

// Datasheet pulse span: 500 us (0 deg) to 2500 us (180 deg) at 50 Hz
#define SERVO_MIN_TICK     102.0f
#define SERVO_MAX_TICK     512.0f
// Phase-stagger each channel by 400 ticks (~1.95 ms) so all 6 servos never pull inrush current together
#define PCA_PHASE_STEP     400

// ==================== RESTING POSTURE & UPRIGHT WAKE STANCE ====================
#define READY_BASE_DEG     90.0f   // default base angle; the live "home" is the variable baseHomeDeg
#define READY_SHOULDER_DEG 45.0f
#define READY_ELBOW_DEG    50.0f
#define READY_WRIST_P_DEG  165.0f
#define READY_WRIST_R_DEG  90.0f

// Upright neutral stance used first when waking from a kneeling position
#define WAKE_NEUTRAL_SHOULDER 85.0f
#define WAKE_NEUTRAL_ELBOW    60.0f
#define WAKE_NEUTRAL_WRIST_P  135.0f

// ==================== LOW HORIZONTAL PICKUP & LEVEL POUR POSES ====================
// Exact horizontal invariant: WristP = 160.0 - Shoulder + Elbow
#define PICK_ALIGN_SHOULDER 85.0f
#define PICK_ALIGN_ELBOW    35.0f

#define PICK_LOW_SHOULDER   110.0f
#define PICK_LOW_ELBOW      15.0f

#define POUR_READY_SHOULDER 80.0f
#define POUR_READY_ELBOW    70.0f

// ==================== GRIPPER & POURING ====================
#define GRIPPER_OPEN_ANGLE         35.0f
#define GRIPPER_REST_ANGLE         75.0f
#define GRIPPER_CLOSED_ANGLE       86.0f
#define POUR_TARGET_ANGLE          175.0f

// ==================== [NEW] SPEEDS (LIQUID HANDLING) ====================
// Every arm speed below is multiplied by MOTION_SCALE.
//   1.00 = the original tuning     0.60 = 40% slower everywhere (current)     0.40 = very gentle
// Change this ONE number to speed the whole robot up or down.
#define MOTION_SCALE               0.60f

#define SERVO_FRAME_MS             20      // Fixed 50 Hz PCA9685 cadence
#define SERVO_EMA_ALPHA            0.20f   // was 0.28: gentler starts and stops on the sticks

#define SMOOTH_WAKE_STEP_DEG       (0.40f * MOTION_SCALE)
#define SMOOTH_ALIGN_STEP_DEG      (0.40f * MOTION_SCALE)
#define SMOOTH_LOWER_STEP_DEG      (0.30f * MOTION_SCALE)
#define SMOOTH_LIFT_STEP_DEG       (0.40f * MOTION_SCALE)
#define SMOOTH_GRIPPER_STEP_DEG    (0.60f * MOTION_SCALE)
#define SMOOTH_POUR_STEP_DEG       0.22f   // already slow and tuned spill-free: not scaled

#define LIFT_JOINT_MAX_SPEED       (0.45f * MOTION_SCALE)   // manual Shoulder & Elbow
#define WRIST_JOINT_MAX_SPEED      (0.55f * MOTION_SCALE)   // manual Base, Wrist & Gripper

#define PICK_GRAB_HOLD_TIME_MS     700
#define PICK_TIMEOUT_HOLD_TIME_MS  2000
#define POUR_HOLD_TIME_MS          3500

// ==================== 4WD DRIVE ====================
#define DRIVE_MIN_PWM              135     // Breakaway floor (the wheels do not turn below this)
#define DRIVE_MAX_PWM              170     // [NEW] was 255. Lower = slower top speed while carrying liquid
#define DRIVE_SLEW_PER_FRAME       8       // [NEW] wheel speed changes at most this much per 20 ms (no sudden jolts)
#define JOY_DEADZONE_LOW           1848    // Matches sender centered deadband
#define JOY_DEADZONE_HIGH          2248
#define JOY_STEER_DEADZONE_LOW     1798
#define JOY_STEER_DEADZONE_HIGH    2298
#define FAILSAFE_TIMEOUT_MS        800

// ==================== L298N MOTOR PINS ====================
#define PIN_ENA            21  // Left bank PWM speed
#define PIN_IN1            47  // Left forward
#define PIN_IN2            48  // Left reverse

#define PIN_IN3            10  // Right forward
#define PIN_IN4            11  // Right reverse
#define PIN_ENB            12  // Right bank PWM speed

// ==================== ESP32-CAM LINK ====================
// The camera sends one text line per frame:  $R,found,ex,ey,area10,seq,locked,ratio,dz*XX
//   ex, ey : thousandths of the half-frame from the gripper MOUTH (ex > 0: target right of it, ey > 0: below it)
//   ratio  : percent, 100 = target at closing depth
//   dz     : millimetres still to travel to closing depth (9999 = camera not calibrated)
#define CAM_SERIAL               Serial1
#define CAM_UART_RX_PIN          18      // <- ESP32-CAM GPIO 14 (TX)
#define CAM_UART_TX_PIN          17      // unused, but UART setup needs a TX pin named
#define CAM_UART_BAUD            115200
#define CAM_DATA_TIMEOUT_MS      400     // camera data older than this = object lost
#define CAM_DZ_UNKNOWN           9999    // the camera's "not calibrated" marker

// Base centring (used inside auto mode only)
#define CAM_BASE_DIR             (-1)    // flip to 1 if the base turns AWAY from the object
#define CAM_BASE_MIN_DEG         20.0f
#define CAM_BASE_MAX_DEG         160.0f
#define CAM_CENTER_ENTER         40      // |ex| <= 40 -> counts as centred
#define CAM_CENTER_EXIT          80      // leaves "centred" only when |ex| > 80
#define CAM_CENTER_MSGS          5       // consecutive camera lines needed to call it centred
#define CAM_KP_DEG_PER_PERMILLE  0.004f  // proportional gain
#define CAM_MAX_MSG_STEP_DEG     1.0f    // max correction per camera line
#define CAM_TRACK_STEP_DEG       (0.40f * MOTION_SCALE)   // base turning speed while centring

// ==================== [NEW] AUTO MODE (Button A, arm mode only) ====================
// Flow: level the gripper -> search (sweep the base) -> centre -> lower in small steps -> close -> lift -> MANUAL
#define SEARCH_MIN_DEG           30.0f   // base sweep limits
#define SEARCH_MAX_DEG           150.0f
#define AUTO_SEARCH_STEP_DEG     0.20f   // 10 deg/s sweep: slow enough for the camera to catch up
#define SEARCH_FOUND_MSGS        3       // consecutive "found" lines before the sweep stops
#define SEARCH_MAX_LEGS          2       // limit-to-limit passes before giving up (2 = whole range once)
#define AUTO_CENTER_TIMEOUT_MS   8000    // centring must finish within this
#define AUTO_TOTAL_TIMEOUT_MS    90000   // whole auto run, then retreat

// ==================== AUTO DRIVE-TO-TARGET (before arm pick) ====================
#define AUTO_DRIVE_PWM_FWD       150     // Gentle forward PWM (just above DRIVE_MIN_PWM = 135)
#define AUTO_DRIVE_PWM_TURN_MAX  15      // Max steering differential while driving forward (FWD - this must stay >= DRIVE_MIN_PWM so the slow wheel still turns)
#define AUTO_DRIVE_PWM_PIVOT     140     // Pivot-in-place wheel speed (must be >= DRIVE_MIN_PWM, else the wheels just whine)
#define AUTO_DRIVE_PIVOT_ENTER   350     // |error| above this: stop and pivot on the spot
#define AUTO_DRIVE_PIVOT_EXIT    200     // |error| below this: resume driving forward (hysteresis, no chatter)
#define AUTO_DRIVE_KP_TURN       0.08f   // Steering gain from camEx (permille -> PWM)
#define AUTO_DRIVE_STOP_DZ_MM    140     // Calibrated: stop driving & switch to arm pick when <= 140 mm away
#define AUTO_DRIVE_STOP_AREA     45      // Uncalibrated fallback: stop driving when area10 >= 45 (4.5% of frame)
#define AUTO_DRIVE_LOST_MS       1200    // If target disappears while driving -> stop wheels & re-search

// ==================== VISION-GUIDED PICK ("stop and look") ====================
#define CAM_LOCK_MSGS            3       // consecutive fresh "locked" lines needed before the gripper closes
#define CAM_STOP_DZ_MM           8       // calibrated: stop descending / allow closing when this close to closing depth
#define CAM_STOP_RATIO           90      // uncalibrated fallback: same idea using the size ratio (percent)
#define PICK_BURST_MS            350     // move for this long...
#define PICK_LOOK_MIN_MS         250     // ...then stand still at least this long
#define PICK_LOOK_MAX_MS         900     // a look with no fresh line this long counts as "target not seen"
#define CAM_SETTLE_MS            150     // only trust camera lines that arrive this long after the motion stopped
#define PICK_LOST_RETREAT_MS     1500    // target unseen this long during centring/descent -> retreat or search again
#define PICK_STALL_MS            3000    // target close enough and centred but never locking this long -> retreat