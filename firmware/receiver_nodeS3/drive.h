#pragma once
/*
  drive.h  -  4WD chassis through the L298N.
  driveMotors(2048, 2048) means "sticks centred" = stop.
*/
#include "robot_state.h"

void driveMotors(int joyY, int joyX, bool ramp = true) {
  int speedForward = 0;
  int speedTurn = 0;

  if (joyY > JOY_DEADZONE_HIGH) {
    speedForward = map(joyY, JOY_DEADZONE_HIGH, 4095, DRIVE_MIN_PWM, DRIVE_MAX_PWM);
  } else if (joyY < JOY_DEADZONE_LOW) {
    speedForward = map(joyY, 0, JOY_DEADZONE_LOW, -DRIVE_MAX_PWM, -DRIVE_MIN_PWM);
  }

  if (joyX > JOY_STEER_DEADZONE_HIGH) {
    speedTurn = map(joyX, JOY_STEER_DEADZONE_HIGH, 4095, DRIVE_MIN_PWM, DRIVE_MAX_PWM);
  } else if (joyX < JOY_STEER_DEADZONE_LOW) {
    speedTurn = map(joyX, 0, JOY_STEER_DEADZONE_LOW, -DRIVE_MAX_PWM, -DRIVE_MIN_PWM);
  }

  int leftMotor  = constrain(speedForward + speedTurn, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);
  int rightMotor = constrain(speedForward - speedTurn, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);

  // Enforce clean zero inside the deadband
  if (abs(leftMotor) < 30)  leftMotor = 0;
  if (abs(rightMotor) < 30) rightMotor = 0;

  // Gentle wheel speed changes (liquid on board): move toward the wanted speed a little per call.
  // stopMotors() skips the ramp, so failsafe and E-stop still stop at once.
  if (ramp) {
    leftMotor  = currentLeftPWM  + constrain(leftMotor  - currentLeftPWM,  -DRIVE_SLEW_PER_FRAME, DRIVE_SLEW_PER_FRAME);
    rightMotor = currentRightPWM + constrain(rightMotor - currentRightPWM, -DRIVE_SLEW_PER_FRAME, DRIVE_SLEW_PER_FRAME);
  }

  currentLeftPWM  = leftMotor;
  currentRightPWM = rightMotor;

  // Left wheel bank (OUT1 / OUT2)
  if (leftMotor > 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
    ledcWrite(PIN_ENA, leftMotor);
  } else if (leftMotor < 0) {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
    ledcWrite(PIN_ENA, -leftMotor);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, LOW);
    ledcWrite(PIN_ENA, 0);
  }

  // Right wheel bank (OUT3 / OUT4)
  if (rightMotor > 0) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
    ledcWrite(PIN_ENB, rightMotor);
  } else if (rightMotor < 0) {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
    ledcWrite(PIN_ENB, -rightMotor);
  } else {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, LOW);
    ledcWrite(PIN_ENB, 0);
  }
}
// Direct PWM control for autonomous visual servoing (uses the same slew-rate ramp for liquid safety)
void driveChassisPWM(int speedForward, int speedTurn, bool ramp = true) {
  int leftMotor  = constrain(speedForward + speedTurn, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);
  int rightMotor = constrain(speedForward - speedTurn, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);

  if (abs(leftMotor) < 30)  leftMotor = 0;
  if (abs(rightMotor) < 30) rightMotor = 0;

  if (ramp) {
    leftMotor  = currentLeftPWM  + constrain(leftMotor  - currentLeftPWM,  -DRIVE_SLEW_PER_FRAME, DRIVE_SLEW_PER_FRAME);
    rightMotor = currentRightPWM + constrain(rightMotor - currentRightPWM, -DRIVE_SLEW_PER_FRAME, DRIVE_SLEW_PER_FRAME);
  }

  currentLeftPWM  = leftMotor;
  currentRightPWM = rightMotor;

  if (leftMotor > 0) {
    digitalWrite(PIN_IN1, HIGH); digitalWrite(PIN_IN2, LOW);
    ledcWrite(PIN_ENA, leftMotor);
  } else if (leftMotor < 0) {
    digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, HIGH);
    ledcWrite(PIN_ENA, -leftMotor);
  } else {
    digitalWrite(PIN_IN1, LOW);  digitalWrite(PIN_IN2, LOW);
    ledcWrite(PIN_ENA, 0);
  }

  if (rightMotor > 0) {
    digitalWrite(PIN_IN3, HIGH); digitalWrite(PIN_IN4, LOW);
    ledcWrite(PIN_ENB, rightMotor);
  } else if (rightMotor < 0) {
    digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, HIGH);
    ledcWrite(PIN_ENB, -rightMotor);
  } else {
    digitalWrite(PIN_IN3, LOW);  digitalWrite(PIN_IN4, LOW);
    ledcWrite(PIN_ENB, 0);
  }
}
void stopMotors() { driveMotors(2048, 2048, false); }   // immediate, no ramp

void driveInit() {                        // set the pins, then make sure the wheels are stopped
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  ledcAttach(PIN_ENA, 1000, 8);
  ledcAttach(PIN_ENB, 1000, 8);
  stopMotors();
}