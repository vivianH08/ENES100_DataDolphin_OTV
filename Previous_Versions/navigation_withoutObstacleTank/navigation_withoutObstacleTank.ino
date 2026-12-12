
#include <Enes100.h>
#include "Tank.h"
#include <math.h>

#define PI 3.1415926535

const char* TEAM_NAME = "Data dolphin";
const byte MISSION_TYPE = DATA;
const int ARUCO_MARKER_ID = 18;
const int ROOM = 1116;

// Angle control parameters
const float ANGLE_TOL_CASE1 = 0.08;
const float ANGLE_TOL_CASE2 = 0.08;

const float KP = 1.2;
const float MAX_OMEGA = 5.5;
const float MIN_OMEGA = 0.7;

// Final rotation parameters
const float FINAL_HEADING = -1.58;
const float FINAL_ANGLE_TOL = 0.08;

// Case coordinates
const float CASE1_X = 0.283;
const float CASE1_Y = 1.562;

const float CASE2_X = 0.235;
const float CASE2_Y = 0.419;

const float ARRIVE_TOL = 0.05;

// Final driving target (NEW)
const float FINAL_X = 3.4;

// Mecanum wheel parameters
const float WHEEL_RADIUS = 0.04952;
const float HALF_LENGTH = 0.073;
const float HALF_WIDTH = 0.237;
const float K = HALF_LENGTH + HALF_WIDTH;

const float MAX_RPM = 200.0;

int taskCase = 1;

enum RobotState {
  STATE_ALIGN,
  STATE_DRIVE,
  STATE_FINAL_ALIGN,
  STATE_FINAL_DRIVE,
  STATE_DONE
};

RobotState state = STATE_ALIGN;

// Normalize angle error
float angleError(float err) {
  while (err > PI) err -= 2.0 * PI;
  while (err < -PI) err += 2.0 * PI;
  return err;
}

void setup() {
  

  Tank.begin();

  Enes100.begin(
    TEAM_NAME,
    MISSION_TYPE,
    ARUCO_MARKER_ID,
    ROOM,
    52,
    50
  );

  delay(800);
}

void loop() {

  // Mission completed: remain stopped
  if (state == STATE_DONE) {
    tankStop();
    return;
  }

  float theta = Enes100.getTheta();
  float x = Enes100.getX();
  float y = Enes100.getY();

  bool markerOk = Enes100.isVisible();
  bool linkOk = Enes100.isConnected();

  if (!markerOk || !linkOk) {
    tankStop();
    Serial.println("Lost marker / WiFi disconnected");
    delay(100);
    return;
  }

  // Determine starting Case
  if (state == STATE_ALIGN) {

    if (y > 0.9565) {
      taskCase = 1;
    }
    else {
      taskCase = 2;
    }
  }

  // Select target heading
  float targetHeading;
  float angleTol;

  switch (taskCase) {

    case 1:
      targetHeading = 3.09;
      angleTol = ANGLE_TOL_CASE1;
      break;

    case 2:
      targetHeading = -0.01;
      angleTol = ANGLE_TOL_CASE2;
      break;

    default:
      tankStop();
      return;
  }

  float hErr = angleError(targetHeading - theta);

  // Calculate distances
  float distToCase1 = sqrt(
    (x - CASE1_X) * (x - CASE1_X) +
    (y - CASE1_Y) * (y - CASE1_Y)
  );

  float distToCase2 = sqrt(
    (x - CASE2_X) * (x - CASE2_X) +
    (y - CASE2_Y) * (y - CASE2_Y)
  );

  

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

      mecanumDrive(0, 0, omega);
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

    if (dist < ARRIVE_TOL) {

      tankStop();

      state = STATE_FINAL_ALIGN;

      delay(200);
      return;
    }

    else {

      tankForward(200);
    }
  }

  // ==================================
  // STATE FINAL ALIGN
  // ==================================

  else if (state == STATE_FINAL_ALIGN) {

    float finalErr = angleError(FINAL_HEADING - theta);

    if (fabs(finalErr) < FINAL_ANGLE_TOL) {

      tankStop();


      // NEW: Start final straight driving
      state = STATE_FINAL_DRIVE;


      delay(200);
      return;
    }

    else {

      float omega = -KP * finalErr;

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

      mecanumDrive(0, 0, omega);
    }
  }

  // ==================================
  // STATE FINAL DRIVE (NEW)
  // ==================================

  else if (state == STATE_FINAL_DRIVE) {


    // Stop when X reaches 3.4
    if (x >= FINAL_X) {

      tankStop();

      state = STATE_DONE;

      return;
    }

    else {

      // Continue moving forward
      tankForward(400);
    }
  }

  delay(60);
}

// ==================================
// Mecanum drive
// ==================================

void mecanumDrive(float vx, float vy, float omega)
{
  float FL = vx - vy + K * omega;
  float FR = vx + vy - K * omega;
  float RL = vx + vy + K * omega;
  float RR = vx - vy - K * omega;

  float rpmFL = FL / WHEEL_RADIUS * 60.0 / (2.0 * PI);
  float rpmFR = FR / WHEEL_RADIUS * 60.0 / (2.0 * PI);
  float rpmRL = RL / WHEEL_RADIUS * 60.0 / (2.0 * PI);
  float rpmRR = RR / WHEEL_RADIUS * 60.0 / (2.0 * PI);

  float maxRPM = max(
    max(abs(rpmFL), abs(rpmFR)),
    max(abs(rpmRL), abs(rpmRR))
  );

  float scale = 1.0;

  if (maxRPM > MAX_RPM) {
    scale = MAX_RPM / maxRPM;
  }

  int pwmFL = constrain(
    (int)(rpmFL * scale / MAX_RPM * 255),
    -255, 255
  );

  int pwmFR = constrain(
    (int)(rpmFR * scale / MAX_RPM * 255),
    -255, 255
  );

  int pwmRL = constrain(
    (int)(rpmRL * scale / MAX_RPM * 255),
    -255, 255
  );

  int pwmRR = constrain(
    (int)(rpmRR * scale / MAX_RPM * 255),
    -255, 255
  );

  driveMotor(1, pwmFL);
  driveMotor(2, pwmRL);
  driveMotor(3, pwmFR);
  driveMotor(4, pwmRR);
}

// ==================================
// Motor control
// ==================================

void driveMotor(int motor, int pwm) {

  switch(motor) {

    case 1: {
      if (pwm > 0) {
        analogWrite(PIN_MOTOR_1_FORWARD, pwm);
        analogWrite(PIN_MOTOR_1_REVERSE, 0);
      }
      else {
        analogWrite(PIN_MOTOR_1_FORWARD, 0);
        analogWrite(PIN_MOTOR_1_REVERSE, -pwm);
      }
      break;
    }

    case 2: {
      if (pwm > 0) {
        analogWrite(PIN_MOTOR_2_FORWARD, pwm);
        analogWrite(PIN_MOTOR_2_REVERSE, 0);
      }
      else {
        analogWrite(PIN_MOTOR_2_FORWARD, 0);
        analogWrite(PIN_MOTOR_2_REVERSE, -pwm);
      }
      break;
    }

    case 3: {
      if (pwm > 0) {
        analogWrite(PIN_MOTOR_3_FORWARD, pwm);
        analogWrite(PIN_MOTOR_3_REVERSE, 0);
      }
      else {
        analogWrite(PIN_MOTOR_3_FORWARD, 0);
        analogWrite(PIN_MOTOR_3_REVERSE, -pwm);
      }
      break;
    }

    case 4: {
      if (pwm > 0) {
        analogWrite(PIN_MOTOR_4_FORWARD, pwm);
        analogWrite(PIN_MOTOR_4_REVERSE, 0);
      }
      else {
        analogWrite(PIN_MOTOR_4_FORWARD, 0);
        analogWrite(PIN_MOTOR_4_REVERSE, -pwm);
      }
      break;
    }
  }
}

// ==================================
// Movement functions
// ==================================

void tankForward(int pwm) {
  float spd = (float)pwm / 255.0 * 0.8;
  mecanumDrive(spd, 0, 0);
}

void tankLeft(int pwm) {
  float omega = (float)pwm / 255.0 * MAX_OMEGA;
  mecanumDrive(0, 0, omega);
}

void tankRight(int pwm) {
  float omega = -(float)pwm / 255.0 * MAX_OMEGA;
  mecanumDrive(0, 0, omega);
}

void tankStop() {
  mecanumDrive(0, 0, 0);
}
