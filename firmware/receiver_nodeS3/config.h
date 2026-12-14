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
#define I2C_CLOCK_HZ       50000   // 50 kHz gives higher noise immunity near motor/servo wires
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
#define FAILSAFE_TIMEOUT_MS        800

// ==================== [NEW] AUTO MODE (Button A): SCAN -> TRACK -> APPROACH a red object ====================
// Scan: the base sweeps left/right (X). After each sweep the ELBOW tilts the camera one level (Y).
// If a full raster finds nothing, the car spins in place a little and the raster starts again.
#define AUTO_SCAN_BASE_MIN         10.0f   // base sweep limits (deg): 10..170 = 160 deg of sweep
#define AUTO_SCAN_BASE_MAX         170.0f  // (raise MIN / lower MAX if the arm, cables or frame hit something)
#define AUTO_TRACK_BASE_MIN_DEG    10.0f   // base limits while following a found object
#define AUTO_TRACK_BASE_MAX_DEG    170.0f
#define AUTO_SCAN_BASE_STEP_DEG    0.267f   // 13.3 deg/s -> one 160 deg sweep takes about 12 s
#define AUTO_SCAN_ELBOW_LOW        20.0f   // first elbow level (deg)
#define AUTO_SCAN_ELBOW_STEP       20.0f   // spacing between levels: 20, 40, 60
#define AUTO_SCAN_LEVELS           3
#define AUTO_SCAN_TILT_STEP_DEG    0.40f   // elbow speed between levels
#define AUTO_SCAN_WRIST_P          110.0f  // fixed wrist pitch during auto (level gripper for shoulder 85 / elbow 35)

#define AUTO_SEEN_MSGS             3       // fresh "red seen" updates in a row before the scan stops
#define AUTO_MIN_RATIO             2       // ignore specks smaller than this % of grasp size
#define AUTO_LOST_MS               1500    // target unseen this long while tracking -> go back to scanning
#define AUTO_CAM_LINK_MS           1000    // no camera data for this long = camera dead: the car will not move

// Car movement while searching
#define AUTO_SPIN_PWM              180     // spin in place (to the right) between raster scans
#define AUTO_SPIN_MS               700     // how long one spin lasts (tune on your floor: ~ how many degrees you want)
#define AUTO_ADVANCE_MS            0       // 0 = never drive forward blindly while searching (no obstacle sensor!)
#define AUTO_ADVANCE_PWM           160
#define AUTO_SPINS_PER_ADVANCE     4       // drive forward once every this many spins (only if AUTO_ADVANCE_MS > 0)

// Tracking and approach
#define AUTO_CENTER_PX             12      // |ex| or |ey| inside this = centred (same as DEAD_X in the camera sketch)
#define AUTO_ELBOW_TRACK           1       // 1 = elbow tilts the camera to keep the object centred vertically
#define AUTO_ELBOW_DIR             (-1)    // flip to 1 if the camera tilts AWAY from the object
#define AUTO_ELBOW_MIN_DEG         10.0f
#define AUTO_ELBOW_MAX_DEG         70.0f
#define AUTO_TURN_DEADBAND_DEG     12.0f   // base within this of straight ahead = car is aligned
#define AUTO_FWD_ALIGN_DEG         30.0f   // base further than this from straight ahead = turn in place first
#define AUTO_TURN_MIN_PWM          150     // turn-in-place PWM range
#define AUTO_TURN_MAX_PWM          210
#define AUTO_TURN_KP               3.0f    // extra PWM per degree of misalignment
#define AUTO_TURN_KP_FWD           4.0f    // gentle steering PWM per degree while driving forward
#define AUTO_MOVE_EX_PX            60      // the car only moves (turns or drives) while |ex| is within this,
#define AUTO_MOVE_EY_PX            100     // and |ey| within this; otherwise it waits for the base/elbow to re-centre
#define AUTO_TRACK_STALL_MS        8000    // car held still this long while tracking (cannot centre it) -> scan again
#define AUTO_APPROACH_PWM          155
#define AUTO_STOP_RATIO            85      // stop when the target reaches this % of its grasp size
#define AUTO_RESUME_RATIO          60      // after arriving, move again only if it drops below this

// ==================== L298N MOTOR PINS ====================
#define PIN_ENA            21  // Left bank PWM speed
#define PIN_IN1            47  // Left forward
#define PIN_IN2            48  // Left reverse

#define PIN_IN3            10  // Right forward
#define PIN_IN4            11  // Right reverse
#define PIN_ENB            12  // Right bank PWM speed

// ==================== [NEW] RECEIVER DRIVING LIGHTS ====================
// Set to free ESP32-S3 GPIOs if wired on the chassis (-1 = disabled)
#define PIN_RX_LED_FL      -1
#define PIN_RX_LED_FR      -1
#define PIN_RX_LED_RL      -1
#define PIN_RX_LED_RR      -1
#define RX_LED_BLINK_MS    400

// ==================== [NEW] ESP32-CAM LINK ====================
// The camera sends one text line per frame:  $R,found,ex,ey,area10,seq,locked,ratio*XX
//   ex, ey : PIXELS (320x240 frame) from the reference point: the gripper-mouth point when the camera is
//            calibrated, otherwise the saved grasp point (ex > 0: target right of it, ey > 0: below it)
//   ratio  : target size as % of its size at the stop distance (100 = arrived), sent by the camera
#define CAM_SERIAL               Serial1
#define CAM_UART_RX_PIN          18      // <- ESP32-CAM GPIO 14 (TX)
#define CAM_UART_TX_PIN          17      // unused, but UART setup needs a TX pin named
#define CAM_UART_BAUD            115200
#define CAM_DATA_TIMEOUT_MS      400     // camera data older than this = object lost

// Idle base centering (arm mode only, wrist roll near neutral)
#define CAM_BASE_DIR             (-1)    // flip to 1 if the base turns AWAY from the object
#define CAM_BASE_MIN_DEG         20.0f
#define CAM_BASE_MAX_DEG         160.0f
#define CAM_CENTER_ENTER         15      // |ex| <= 15 px -> counts as centred
#define CAM_CENTER_EXIT          30      // leaves "centred" only when |ex| > 30 px
#define CAM_CENTER_MSGS          5       // consecutive camera lines needed to call it centred
#define CAM_KP_DEG_PER_PERMILLE  0.03f   // proportional gain, degrees per PIXEL of error (name kept; ex is in pixels now)
#define CAM_MAX_MSG_STEP_DEG     1.5f    // max correction per camera line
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