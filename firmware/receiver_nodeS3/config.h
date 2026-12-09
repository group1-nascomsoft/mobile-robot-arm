#pragma once
/*
  config.h  -  every setting for the S3 arm + chassis receiver in one place.
  The tuned motion constants are copied unchanged from the friend's sketch.
  New settings are in the sections marked [NEW].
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

// ==================== SERVO SPEEDS ====================
#define SERVO_FRAME_MS             20      // Fixed 50 Hz PCA9685 cadence
#define SERVO_EMA_ALPHA            0.28f   // Smooths manual start/stop edges

#define SMOOTH_WAKE_STEP_DEG       0.40f   // 20.0 deg/s glide
#define SMOOTH_ALIGN_STEP_DEG      0.40f   // 20.0 deg/s
#define SMOOTH_LOWER_STEP_DEG      0.30f   // 15.0 deg/s gentle descent
#define SMOOTH_LIFT_STEP_DEG       0.40f   // 20.0 deg/s controlled lift
#define SMOOTH_GRIPPER_STEP_DEG    0.60f   // Smooth clamp
#define SMOOTH_POUR_STEP_DEG       0.22f   // 11.0 deg/s spill-free pour tilt

#define LIFT_JOINT_MAX_SPEED       0.45f   // 22.5 deg/s max on Shoulder & Elbow
#define WRIST_JOINT_MAX_SPEED      0.55f   // 27.5 deg/s max on Base, Wrist & Gripper

#define PICK_GRAB_HOLD_TIME_MS     700
#define PICK_TIMEOUT_HOLD_TIME_MS  2000
#define POUR_HOLD_TIME_MS          3500

// ==================== 4WD DRIVE PWM & DEADZONES ====================
#define DRIVE_MIN_PWM              135     // Breakaway floor
#define DRIVE_MAX_PWM              255
#define JOY_DEADZONE_LOW           1848    // Matches sender centered deadband
#define JOY_DEADZONE_HIGH          2248
#define JOY_STEER_DEADZONE_LOW     1798
#define JOY_STEER_DEADZONE_HIGH    2298
#define FAILSAFE_TIMEOUT_MS        450

// ==================== L298N MOTOR PINS ====================
#define PIN_ENA            21  // Left bank PWM speed
#define PIN_IN1            47  // Left forward
#define PIN_IN2            48  // Left reverse

#define PIN_IN3            10  // Right forward
#define PIN_IN4            11  // Right reverse
#define PIN_ENB            12  // Right bank PWM speed

// ==================== [NEW] ESP32-CAM LINK ====================
// The camera sends one text line per frame:  $R,found,ex,ey,area10,seq,locked,ratio*XX
//   ex, ey : thousandths of the half-frame from the GRASP POINT (ex > 0: target right of it, ey > 0: below it)
//   ratio  : target size as % of its size at the grasp point (100 = grasp distance)
#define CAM_SERIAL               Serial1
#define CAM_UART_RX_PIN          18      // <- ESP32-CAM GPIO 14 (TX)
#define CAM_UART_TX_PIN          17      // unused, but UART setup needs a TX pin named
#define CAM_UART_BAUD            115200
#define CAM_DATA_TIMEOUT_MS      400     // camera data older than this = object lost

// Idle base centering (arm mode only, wrist roll near neutral)
#define CAM_BASE_DIR             (-1)    // flip to 1 if the base turns AWAY from the object
#define CAM_BASE_MIN_DEG         20.0f
#define CAM_BASE_MAX_DEG         160.0f
#define CAM_CENTER_ENTER         40      // |ex| <= 40 -> counts as centred
#define CAM_CENTER_EXIT          80      // leaves "centred" only when |ex| > 80
#define CAM_CENTER_MSGS          5       // consecutive camera lines needed to call it centred
#define CAM_KP_DEG_PER_PERMILLE  0.004f  // proportional gain
#define CAM_MAX_MSG_STEP_DEG     1.0f    // max correction per camera line
#define CAM_TRACK_STEP_DEG       0.40f   // 20 deg/s, same gentle speed as the macros
#define CAM_LOST_RESET_MS        5000    // object gone this long -> base home goes back to 90
#define CAM_DEFAULT_BASE_DEG     90.0f
#define CAM_ROLL_NEUTRAL_TOL_DEG 8.0f    // the image rotates with wrist roll, so only track near neutral

// ==================== [NEW] VISION-GUIDED PICK ("stop and look") ====================
#define CAM_LOCK_MSGS            3       // consecutive fresh "locked" lines needed before the gripper closes
#define CAM_STOP_RATIO           90      // stop descending when the target looks 90% of its grasp size
#define PICK_BURST_MS            350     // move for this long...
#define PICK_LOOK_MIN_MS         250     // ...then stand still at least this long
#define PICK_LOOK_MAX_MS         900     // a look with no fresh line this long counts as "target not seen"
#define CAM_SETTLE_MS            150     // only trust camera lines that arrive this long after the motion stopped
#define PICK_LOST_RETREAT_MS     1500    // target unseen this long during the descent -> retreat
#define PICK_STALL_MS            3000    // target big enough and centred but never locking this long -> retreat
