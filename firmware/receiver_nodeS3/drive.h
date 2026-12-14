#pragma once
/*
  drive.h  -  4WD chassis through the L298N. The driving maths is the friend's tested code.
  driveMotors(2048, 2048) means "sticks centred" = stop.
*/
#include "robot_state.h"

void driveWheels(int leftMotor, int rightMotor);

void driveMotors(int joyY, int joyX) {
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
  driveWheels(leftMotor, rightMotor);
}

// Sets the two wheel banks directly (-255..255 each). Used by AUTO mode.
void driveWheels(int leftMotor, int rightMotor) {
  leftMotor  = constrain(leftMotor,  -DRIVE_MAX_PWM, DRIVE_MAX_PWM);
  rightMotor = constrain(rightMotor, -DRIVE_MAX_PWM, DRIVE_MAX_PWM);

  // Enforce clean zero inside the deadband
  if (abs(leftMotor) < 30)  leftMotor = 0;
  if (abs(rightMotor) < 30) rightMotor = 0;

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

void stopMotors() { driveMotors(2048, 2048); }

void driveInit() {                        // set the pins, then make sure the wheels are stopped
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  ledcAttach(PIN_ENA, 1000, 8);
  ledcAttach(PIN_ENB, 1000, 8);
  stopMotors();
}