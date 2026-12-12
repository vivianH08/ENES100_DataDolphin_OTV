
#include <Enes100.h>
#include <math.h>

#define PI 3.1415926535

const char* TEAM_NAME = "Data dolphin";
const byte MISSION_TYPE = DATA;
const int ARUCO_MARKER_ID = 92;
const int ROOM = 1201;

// ==================================
// Motor Pins
// ==================================

// Motor A - Front Left
const int IN1 = 6;
const int IN2 = 12;
const int ENA = 5;

// Motor B - Front Right
const int IN3 = 4;
const int IN4 = 2;
const int ENB = 11;

// Motor C - Back Right
const int IN5 = 8;
const int IN6 = 7;
const int ENC = 10;

// Motor D - Back Left
const int IN7 = 9;
const int IN8 = 13;
const int ENDD = 3;

// ==================================
// Angle control parameters
// ==================================

const float ANGLE_TOL_CASE1 = 0.06;
const float ANGLE_TOL_CASE2 = 0.06;

const float KP = 1.2;
const float MAX_OMEGA = 5.5;
const float MIN_OMEGA = 0.7;

const int MIN_TURN_PWM = 200;

// ==================================
// Case coordinates
// ==================================

const float CASE1_X = 0.426;
const float CASE1_Y = 1.305;

const float CASE2_X = 0.235;
const float CASE2_Y = 0.419;

const float ARRIVE_TOL = 0.05;

int taskCase = 1;

enum RobotState {
  STATE_ALIGN,
  STATE_DRIVE,
  STATE_DONE
};

RobotState state = STATE_ALIGN;

// ==================================
// Normalize angle error
// ==================================

float angleError(float err) {
  while (err > PI) err -= 2.0 * PI;
  while (err < -PI) err += 2.0 * PI;
  return err;
}

// ==================================
// Motor initialization
// ==================================

void setupMotors() {

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(ENA, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  pinMode(ENB, OUTPUT);

  pinMode(IN5, OUTPUT);
  pinMode(IN6, OUTPUT);
  pinMode(ENC, OUTPUT);

  pinMode(IN7, OUTPUT);
  pinMode(IN8, OUTPUT);
  pinMode(ENDD, OUTPUT);

  tankStop();
}

// ==================================
// Setup
// ==================================

void setup() {

  setupMotors();

  Enes100.begin(
    TEAM_NAME,
    MISSION_TYPE,
    ARUCO_MARKER_ID,
    ROOM
  );

  delay(800);
}

// ==================================
// Main loop
// ==================================

void loop() {

  // Mission completed
  if (state == STATE_DONE) {
    tankStop();
    return;
  }

  float theta = Enes100.getTheta();
  float x = Enes100.getX();
  float y = Enes100.getY();



  // ==================================
  // Determine starting Case
  // ==================================

  if (state == STATE_ALIGN) {

    if (y > 0.9565) {
      taskCase = 1;
    }
    else {
      taskCase = 2;
    }
  }

  // ==================================
  // Select target heading
  // ==================================

  float targetHeading;
  float angleTol;

  switch (taskCase) {

    case 1:
      targetHeading = 3.09;
      angleTol = ANGLE_TOL_CASE1;
      break;

    case 2:
      targetHeading = -3.06;
      angleTol = ANGLE_TOL_CASE2;
      break;

    default:
      tankStop();
      return;
  }

  float hErr = angleError(targetHeading - theta);

  // ==================================
  // STATE ALIGN
  // ==================================

  if (state == STATE_ALIGN) {

    if (fabs(hErr) < angleTol) {

      tankStop();

      state = STATE_DRIVE;

      delay(200);
      return;
    }

    else {

      float omega = -KP * hErr;

      if (fabs(omega) < MIN_OMEGA) {

        if (omega > 0) {
          omega = MIN_OMEGA;
        }
        else {
          omega = -MIN_OMEGA;
        }
      }

      omega = constrain(
        omega,
        -MAX_OMEGA,
        MAX_OMEGA
      );

      tankRotate(omega);
    }
  }

  // ==================================
  // STATE DRIVE
  // ==================================

  else if (state == STATE_DRIVE) {

    float destX;
    float destY;

    // Case 1 -> Case 2
    if (taskCase == 1) {
      destX = CASE2_X;
      destY = CASE2_Y;
    }

    // Case 2 -> Case 1
    else {
      destX = CASE1_X;
      destY = CASE1_Y;
    }

    float dist = sqrt(
      (x - destX) * (x - destX) +
      (y - destY) * (y - destY)
    );

    // Stop within 150 mm
    if (dist <= ARRIVE_TOL) {

      tankStop();

      state = STATE_DONE;

      return;
    }

    else {

      tankForward(-255);
    }
  }

  delay(60);
}

// ==================================
// Individual motor control
// ==================================

// Motor 1 = Front Left
// Motor 2 = Front Right
// Motor 3 = Back Right
// Motor 4 = Back Left

void driveMotor(int motor, int pwm) {

  int pin1;
  int pin2;
  int enablePin;

  switch (motor) {

    case 1:
      pin1 = IN1;
      pin2 = IN2;
      enablePin = ENA;
      break;

    case 2:
      pin1 = IN3;
      pin2 = IN4;
      enablePin = ENB;
      break;

    case 3:
      pin1 = IN5;
      pin2 = IN6;
      enablePin = ENC;
      break;

    case 4:
      pin1 = IN7;
      pin2 = IN8;
      enablePin = ENDD;
      break;

    default:
      return;
  }

  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {

    // Forward - verified motor direction
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);

    analogWrite(enablePin, pwm);
  }

  else if (pwm < 0) {

    // Reverse
    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);

    analogWrite(enablePin, -pwm);
  }

  else {

    analogWrite(enablePin, 0);

    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
  }
}

// ==================================
// Differential drive
// ==================================

void differentialDrive(int leftPWM, int rightPWM) {

  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  // Left side
  driveMotor(1, leftPWM);
  driveMotor(4, leftPWM);

  // Right side
  driveMotor(2, rightPWM);
  driveMotor(3, rightPWM);
}

// ==================================
// Rotation control
// ==================================

void tankRotate(float omega) {

  if (omega == 0) {
    tankStop();
    return;
  }

  int turnPWM = (int)(
    fabs(omega) / MAX_OMEGA * 255.0
  );

  turnPWM = constrain(
    turnPWM,
    MIN_TURN_PWM,
    255
  );

  if (omega > 0) {

    // Left wheels forward
    // Right wheels backward
    differentialDrive(turnPWM, -turnPWM);
  }

  else {

    // Left wheels backward
    // Right wheels forward
    differentialDrive(-turnPWM, turnPWM);
  }
}

// ==================================
// Forward movement
// ==================================

void tankForward(int pwm) {

  differentialDrive(pwm, pwm);
}

// ==================================
// Stop
// ==================================

void tankStop() {

  differentialDrive(0, 0);
}
