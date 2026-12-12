
#include <Enes100.h>
#include <math.h>

#define PI 3.1415926535

// ==================================
// ENES100 Configuration
// ==================================

const char* TEAM_NAME = "Data dolphin";
const byte MISSION_TYPE = DATA;
const int ARUCO_MARKER_ID = 92;
const int ROOM = 1116;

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
// Movement Parameters
// ==================================

const int SPEED = 255;

const float CHECK_X = 2.78;
const float X_TOL = 0.05;

const float Y_CHECK = 0.785;

const float TARGET_Y = 0.369;
const float Y_TOL = 0.05;

const float FINAL_X = 3.90;

const float SIDE_HEADING = -0.02;
const float FINAL_HEADING = 1.538;

// ==================================
// Rotation Parameters
// ==================================

const float ANGLE_TOL = 0.06;

const float KP = 1.2;
const float MAX_OMEGA = 5.5;
const float MIN_OMEGA = 0.7;

const int MIN_TURN_PWM = 200;

// ==================================
// Robot States
// ==================================

enum RobotState {
  STATE_FORWARD,
  STATE_TURN_SIDE,
  STATE_MOVE_SIDE,
  STATE_TURN_FINAL,
  STATE_CONTINUE,
  STATE_DONE
};

RobotState state = STATE_FORWARD;

// ==================================
// Angle Normalization
// ==================================

float angleError(float err) {

  while (err > PI) {
    err -= 2.0 * PI;
  }

  while (err < -PI) {
    err += 2.0 * PI;
  }

  return err;
}

// ==================================
// Motor Control
// ==================================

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

    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);
    analogWrite(enablePin, pwm);

  } else if (pwm < 0) {

    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);
    analogWrite(enablePin, -pwm);

  } else {

    analogWrite(enablePin, 0);
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
  }
}

// ==================================
// Differential Drive
// ==================================

void differentialDrive(int leftPWM, int rightPWM) {

  driveMotor(1, leftPWM);
  driveMotor(4, leftPWM);

  driveMotor(2, rightPWM);
  driveMotor(3, rightPWM);
}

void tankForward(int pwm) {
  differentialDrive(pwm, pwm);
}

void tankStop() {
  differentialDrive(0, 0);
}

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

    differentialDrive(turnPWM, -turnPWM);

  } else {

    differentialDrive(-turnPWM, turnPWM);
  }
}

// ==================================
// Rotate to Target Heading
// ==================================

bool rotateTo(float targetHeading, float theta) {

  float hErr = angleError(targetHeading - theta);

  if (fabs(hErr) <= ANGLE_TOL) {

    tankStop();
    return true;
  }

  float omega = KP * hErr;

  if (fabs(omega) < MIN_OMEGA) {

    if (omega > 0) {

      omega = MIN_OMEGA;

    } else {

      omega = -MIN_OMEGA;
    }
  }

  omega = constrain(
    omega,
    -MAX_OMEGA,
    MAX_OMEGA
  );

  tankRotate(omega);

  return false;
}

// ==================================
// Setup
// ==================================

void setup() {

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

  Serial.begin(115200);

  Enes100.begin(
    TEAM_NAME,
    MISSION_TYPE,
    ARUCO_MARKER_ID,
    ROOM
  );

  delay(800);
}

// ==================================
// Main Loop
// ==================================

void loop() {

  // Final state: never move again
  if (state == STATE_DONE) {

    tankStop();
    return;
  }

  // Stop if localization is unavailable
  if (!Enes100.isConnected() ||
      !Enes100.isVisible()) {

    tankStop();
    return;
  }

  float x = Enes100.getX();
  float y = Enes100.getY();
  float theta = Enes100.getTheta();

  // ==================================
  // GLOBAL FINAL STOP
  // ==================================

  if (x >= FINAL_X) {

    tankStop();
    state = STATE_DONE;

    Serial.println("FINAL STOP");
    return;
  }

  // ==================================
  // STATE MACHINE
  // ==================================

  switch (state) {

    // ------------------------------
    // 1. Forward until X >= 2.73
    // ------------------------------

    case STATE_FORWARD:

      if (x >= CHECK_X - X_TOL) {

        tankStop();

        Serial.print("CHECK X = ");
        Serial.println(x, 4);

        Serial.print("CHECK Y = ");
        Serial.println(y, 4);

        Serial.print("CHECK THETA = ");
        Serial.println(theta, 4);

        // Check Y only once
        // Turn only when Y > 0.785

        if (y > Y_CHECK) {

          state = STATE_TURN_SIDE;

          Serial.println("TURN SIDE");

        } else {

          state = STATE_CONTINUE;

          Serial.println("CONTINUE STRAIGHT");
        }

        return;
      }

      tankForward(SPEED);
      break;

    // ------------------------------
    // 2. Turn to -0.02 rad
    // ------------------------------

    case STATE_TURN_SIDE:

      if (rotateTo(SIDE_HEADING, theta)) {

        tankStop();

        state = STATE_MOVE_SIDE;

        Serial.println("SIDE TURN COMPLETE");

        return;
      }

      break;

    // ------------------------------
    // 3. Move until Y <= 0.419
    // Target Y = 0.369
    // Tolerance = 0.05
    // ------------------------------

    case STATE_MOVE_SIDE:

      if (y <= TARGET_Y + Y_TOL) {

        tankStop();

        state = STATE_TURN_FINAL;

        Serial.print("TARGET Y REACHED: ");
        Serial.println(y, 4);

        return;
      }

      tankForward(SPEED);
      break;

    // ------------------------------
    // 4. Turn to 1.538 rad
    // ------------------------------

    case STATE_TURN_FINAL:

      if (rotateTo(FINAL_HEADING, theta)) {

        tankStop();

        state = STATE_CONTINUE;

        Serial.println("FINAL TURN COMPLETE");

        return;
      }

      break;

    // ------------------------------
    // 5. Continue straight
    // ------------------------------

    case STATE_CONTINUE:

      tankForward(SPEED);
      break;

    // ------------------------------
    // 6. Stop permanently
    // ------------------------------

    case STATE_DONE:

      tankStop();
      return;
  }
}
