#include <Enes100.h>
#include <math.h>

#define PI 3.1415926535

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
// Original Angle Control Parameters
// ==================================

const float ANGLE_TOL_CASE1 = 0.06;
const float ANGLE_TOL_CASE2 = 0.06;

const float KP = 1.2;
const float MAX_OMEGA = 5.5;
const float MIN_OMEGA = 0.7;

const int MIN_TURN_PWM = 200;
const int FORWARD_SPEED = 255;

// ==================================
// Mission Target Coordinates
// ==================================

const float CASE1_X = 0.357;
const float CASE1_Y = 1.212;

const float CASE2_X = 0.265;
const float CASE2_Y = 0.728;

// Initial departure heading
const float CASE1_TO_CASE2_HEADING = -0.011;
const float CASE2_TO_CASE1_HEADING = 3.104;

// Final mission heading
const float CASE1_TO_CASE2_FINAL_HEADING = -0.03;
const float CASE2_TO_CASE1_FINAL_HEADING = 3.104;

// ==================================
// Precision Positioning Parameters
// ==================================

const float PRECISION_START_DIST = 0.10;

const float ARRIVE_TOL = 0.01;
const float PRECISION_ANGLE_TOL = 0.05;

const int PRECISION_FORWARD_PWM = 180;
const int PRECISION_TURN_PWM = 150;

const unsigned long MIN_FORWARD_PULSE = 40UL;
const unsigned long MAX_FORWARD_PULSE = 100UL;

const unsigned long MIN_TURN_PULSE = 30UL;
const unsigned long MAX_TURN_PULSE = 100UL;

const unsigned long SETTLE_TIME = 300UL;
const unsigned long PRECISION_TIMEOUT = 30000UL;

const int REQUIRED_STABLE_CHECKS = 3;

unsigned long precisionStartTime = 0;
int stableChecks = 0;

bool precisionSucceeded = false;

// ==================================
// Case Selection
// ==================================

int taskCase = 1;

// ==================================
// Heading Correction Timer
// ==================================

const unsigned long CORRECTION_INTERVAL = 3500UL;

unsigned long driveStartTime = 0;
bool driveTimerRunning = false;

// ==================================
// Robot States
// ==================================

enum RobotState {

  STATE_ALIGN,
  STATE_DRIVE,
  STATE_CORRECT_HEADING,
  STATE_PRECISION,
  STATE_DONE

};

RobotState state = STATE_ALIGN;

// ==================================
// Normalize Angle Error
// ==================================

float angleError(float err) {

  while (err > PI) err -= 2.0 * PI;

  while (err < -PI) err += 2.0 * PI;

  return err;
}

// ==================================
// Individual Motor Control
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
// Forward Movement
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

// ==================================
// Original Rotation Control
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

    differentialDrive(
      turnPWM,
      -turnPWM
    );

  } else {

    differentialDrive(
      -turnPWM,
      turnPWM
    );
  }
}

// ==================================
// Original Heading Correction
// ==================================

void correctHeading(float err) {

  float omega = KP * err;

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
}

// ==================================
// Precision Rotation
// Does not use MIN_TURN_PWM
// ==================================

void precisionRotate(float err) {

  float ratio = fabs(err) / 0.35;

  ratio = constrain(ratio, 0.0f, 1.0f);

  unsigned long pulseTime =
    MIN_TURN_PULSE +
    (unsigned long)(
      ratio * (MAX_TURN_PULSE - MIN_TURN_PULSE)
    );

  if (err > 0) {

    differentialDrive(
      PRECISION_TURN_PWM,
      -PRECISION_TURN_PWM
    );

  } else {

    differentialDrive(
      -PRECISION_TURN_PWM,
      PRECISION_TURN_PWM
    );
  }

  delay(pulseTime);

  tankStop();

  delay(SETTLE_TIME);
}

// ==================================
// Precision Forward Movement
// ==================================

void precisionForward(float dist) {

  float ratio =
    (dist - ARRIVE_TOL) /
    (PRECISION_START_DIST - ARRIVE_TOL);

  ratio = constrain(ratio, 0.0f, 1.0f);

  unsigned long pulseTime =
    MIN_FORWARD_PULSE +
    (unsigned long)(
      ratio *
      (MAX_FORWARD_PULSE - MIN_FORWARD_PULSE)
    );

  tankForward(PRECISION_FORWARD_PWM);

  delay(pulseTime);

  tankStop();

  delay(SETTLE_TIME);
}

// ==================================
// Enter Precision Mode
// ==================================

void startPrecision() {

  tankStop();

  driveTimerRunning = false;

  stableChecks = 0;

  precisionSucceeded = false;

  precisionStartTime = millis();

  state = STATE_PRECISION;

  delay(SETTLE_TIME);
}

// ==================================
// Motor Initialization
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
// Main Loop
// ==================================

void loop() {

  if (state == STATE_DONE) {

    tankStop();

    return;
  }

  // ==================================
  // Read Current Position
  // ==================================

  float theta = Enes100.getTheta();
  float x = Enes100.getX();
  float y = Enes100.getY();

  // Reject invalid numerical readings

  if (!isfinite(x) ||
      !isfinite(y) ||
      !isfinite(theta)) {

    tankStop();

    stableChecks = 0;
    driveTimerRunning = false;

    delay(60);

    return;
  }

  // ==================================
  // Determine Starting Case Once
  // ==================================

 if (state == STATE_ALIGN) {

    if (y > 0.9565) {
        taskCase = 1;
    } else {
        taskCase = 2;
    }
}

  // ==================================
  // Select Destination and Heading
  // ==================================

  float targetHeading;
  float finalHeading;
  float angleTol;

  float destX;
  float destY;

  switch (taskCase) {

    case 1:

      // Case1 -> Case2

      targetHeading = CASE1_TO_CASE2_HEADING;
      finalHeading = CASE1_TO_CASE2_FINAL_HEADING;
      angleTol = ANGLE_TOL_CASE1;

      destX = CASE2_X;
      destY = CASE2_Y;

      break;

    case 2:

      // Case2 -> Case1

      targetHeading = CASE2_TO_CASE1_HEADING;
      finalHeading = CASE2_TO_CASE1_FINAL_HEADING;
      angleTol = ANGLE_TOL_CASE2;

      destX = CASE1_X;
      destY = CASE1_Y;

      break;

    default:

      tankStop();

      return;
  }

  float dx = destX - x;
  float dy = destY - y;

  float dist = sqrt(
    dx * dx + dy * dy
  );

  float hErr = angleError(
    targetHeading - theta
  );

  // ==================================
  // STATE ALIGN
  // ==================================

  if (state == STATE_ALIGN) {

    if (fabs(hErr) < angleTol) {

      tankStop();

      state = STATE_DRIVE;

      driveTimerRunning = false;

      delay(200);

      return;

    } else {

      correctHeading(hErr);
    }
  }

  // ==================================
  // STATE DRIVE
  // ==================================

  else if (state == STATE_DRIVE) {

    // Enter precision mode within 10 cm

    if (dist <= PRECISION_START_DIST) {

      startPrecision();

      return;
    }

    if (!driveTimerRunning) {

      driveStartTime = millis();

      driveTimerRunning = true;
    }

    // Original 2-second heading correction

    if (millis() - driveStartTime >=
        CORRECTION_INTERVAL) {

      tankStop();

      driveTimerRunning = false;

      state = STATE_CORRECT_HEADING;

      return;
    }

    tankForward(FORWARD_SPEED);
  }

  // ==================================
  // STATE CORRECT HEADING
  // ==================================

  else if (state == STATE_CORRECT_HEADING) {

    if (dist <= PRECISION_START_DIST) {

      startPrecision();

      return;
    }

    float correctedHeading = atan2(
      dx,
      -dy
    );

    float correctionError = angleError(
      correctedHeading - theta
    );

    if (fabs(correctionError) < angleTol) {

      tankStop();

      state = STATE_DRIVE;

      driveTimerRunning = false;

      delay(200);

      return;
    }

    correctHeading(correctionError);
  }

  // ==================================
  // STATE PRECISION
  // ==================================

  else if (state == STATE_PRECISION) {

    tankStop();

    Enes100.print("Distance error (m): ");
    Enes100.println(dist);

    Enes100.print("Current theta: ");
    Enes100.println(theta);

    Enes100.print("Final angle error: ");
    Enes100.println(angleError(finalHeading - theta));

    Enes100.print("Stable checks: ");
    Enes100.println(stableChecks);

    // Stop standalone test if precision
    // positioning takes too long.

    if (millis() - precisionStartTime >=
        PRECISION_TIMEOUT) {

      precisionSucceeded = false;

      state = STATE_DONE;

      return;
    }

    // ----------------------------------
    // Step 1: Correct XY Position
    // ----------------------------------

    if (dist > ARRIVE_TOL) {

      stableChecks = 0;

      float correctedHeading = atan2(
        dx,
        -dy
      );

      float correctionError = angleError(
        correctedHeading - theta
      );

      // Turn toward the target coordinates

      if (fabs(correctionError) >
          PRECISION_ANGLE_TOL) {

        precisionRotate(correctionError);

        return;
      }

      // Move toward target coordinates

      precisionForward(dist);

      return;
    }

    // ----------------------------------
    // Step 2: Restore Mission Heading
    // ----------------------------------

    float finalError = angleError(
    finalHeading - theta
);

if (fabs(finalError) >
    PRECISION_ANGLE_TOL) {

    stableChecks = 0;

    const int FINAL_TURN_PWM = 200;

    float ratio = fabs(finalError) / 0.35;
    ratio = constrain(ratio, 0.0f, 1.0f);

    unsigned long pulseTime =
        60UL + (unsigned long)(ratio * 40UL);

    if (finalError > 0) {

        differentialDrive(
            FINAL_TURN_PWM,
            -FINAL_TURN_PWM
        );

    } else {

        differentialDrive(
            -FINAL_TURN_PWM,
            FINAL_TURN_PWM
        );

    }

    delay(pulseTime);

    tankStop();

    delay(SETTLE_TIME);

    return;
}

    // ----------------------------------
    // Step 3: Verify Position and Heading
    // ----------------------------------

    if (dist <= ARRIVE_TOL &&
        fabs(finalError) <= PRECISION_ANGLE_TOL) {

      tankStop();

      stableChecks++;

      if (stableChecks >= REQUIRED_STABLE_CHECKS) {

        precisionSucceeded = true;

        state = STATE_DONE;

        return;
      }

      delay(SETTLE_TIME);

      return;
    }

    stableChecks = 0;
  }

  delay(60);
}