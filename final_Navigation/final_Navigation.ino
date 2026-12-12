#include <Enes100.h>
#include <math.h>
#include <Servo.h>

#define PI 3.1415926535

// ==================================
// ENES100 Configuration
// ==================================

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
// Ultrasonic Sensor
// ==================================

const int trigPin = A0;
const int echoPin = A1;

const float ROW1_OBSTACLE_THRESHOLD = 18.0;
const float ROW2_OBSTACLE_THRESHOLD = 18.0;

const unsigned long SENSOR_TIMEOUT = 30000UL;
const unsigned long SENSOR_INTERVAL = 300UL;

unsigned long lastSensorTime = 0;
bool sensorHasRun = false;

// ==================================
// Shared Rotation Parameters
// ==================================

const float KP = 1.2;
const float MAX_OMEGA = 5.5;
const float MIN_OMEGA = 0.7;

const int MIN_TURN_PWM = 200;

// ==================================
// Movement Parameters
// ==================================

const int FORWARD_SPEED = 255;
const int SIDE_SPEED = 255;
const int SPEED = 255;

// Original NAV3 tolerances
const float X_TOL = 0.05;
const float Y_TOL = 0.05;

// Updated NAV2 tolerances
const float NAV2_X_TOL = 0.03;
const float ROW2_X_TOL = 0.01;
const float NAV2_Y_TOL = 0.02;

// ==================================
// Starting Positions
// ==================================

const float CASE1_X = 0.391;
const float CASE1_Y = 1.309;

const float CASE2_X = 0.256;
const float CASE2_Y = 0.787;

// ==================================
// NAV1 Parameters
// ==================================

const float ANGLE_TOL_CASE1 = 0.06;
const float ANGLE_TOL_CASE2 = 0.06;



// ==================================
// Mission Target Coordinates
// ==================================

const float NAV1_CASE1_X = 0.357;
const float NAV1_CASE1_Y = 1.212;

const float NAV1_CASE2_X = 0.265;
const float NAV1_CASE2_Y = 0.728;

// Initial departure heading
const float CASE1_TO_CASE2_HEADING = -0.011;
const float CASE2_TO_CASE1_HEADING = 3.104;

// Final mission heading
const float CASE1_TO_CASE2_FINAL_HEADING = -0.03;
const float CASE2_TO_CASE1_FINAL_HEADING = 3.120;

// ==================================
// Precision Positioning Parameters
// ==================================

const float PRECISION_START_DIST = 0.10;

const float ARRIVE_TOL = 0.02;
const float PRECISION_ANGLE_TOL = 0.06;

const float FINAL_ANGLE_TOL = 0.05;
const float FINAL_MAX_ANGLE = 0.08727;
const int FINAL_TURN_PWM = 150;

const unsigned long FINAL_MIN_PULSE = 15UL;
const unsigned long FINAL_MAX_PULSE = 50UL;

const int PRECISION_FORWARD_PWM = 180;
const int PRECISION_TURN_PWM = 150;

const unsigned long MIN_FORWARD_PULSE = 40UL;
const unsigned long MAX_FORWARD_PULSE = 100UL;

const unsigned long MIN_TURN_PULSE = 30UL;
const unsigned long MAX_TURN_PULSE = 100UL;

const unsigned long SETTLE_TIME = 300UL;
const unsigned long PRECISION_TIMEOUT = 30000UL;

const unsigned long FINAL_SETTLE_TIME = 1000UL;

const int REQUIRED_STABLE_CHECKS = 1;

unsigned long precisionStartTime = 0;
int stableChecks = 0;

bool precisionSucceeded = false;
bool positionReached = false;

// ==================================
// Case Selection
// ==================================

int nav1Case = 1;

// ==================================
// Heading Correction Timer
// ==================================

const unsigned long CORRECTION_INTERVAL = 3500UL;

unsigned long driveStartTime = 0;
bool driveTimerRunning = false;

// ==================================
// NAV2 Parameters
// ==================================

const float NAV2_ANGLE_TOL = 0.15;

// First Row Waypoints

const float WP1_X = 0.700;
const float WP1_Y = 1.520;

const float MID2_X = 0.778;
const float MID2_Y = 0.913;

const float WP3_X = 0.700;
const float WP3_Y = 0.276;

// Second Row Waypoints

const float WP2_X = 1.714;
const float WP2_Y = 1.571;

const float MID_X = 1.724;
const float MID_Y = 0.905;

const float WP4_X = 1.660;
const float WP4_Y = 0.276;

// Navigation X Coordinates

const float ROW1_TARGET_X = 0.700;
const float ROW2_START_X = 1.60;
const float ROW2_TARGET_X = 1.710;

const float NAV2_END_X = 2.73;

// NAV2 Heading Parameters

const float TARGET_HEADING = 1.58;

const float RIGHT_HEADING =
    TARGET_HEADING - PI / 2.0;

const float LEFT_HEADING =
    TARGET_HEADING + PI / 2.0;

// ==================================
// NAV3 Parameters
// ==================================

const float CHECK_X = 2.78;

const float Y_CHECK = 0.785;
const float TARGET_Y = 0.369;

const float FINAL_X = 3.90;

const float SIDE_HEADING = -0.02;
const float FINAL_HEADING = 1.538;

const float NAV3_ANGLE_TOL = 0.06;

// ==================================
// DATA Mission Parameters
// ==================================

const int hallPin = A2;
const int SERVO_PIN = A5;

const int DOWN_TIME_MS = 3000;
const int UP_TIME_MS = 3000;
const int HOLD_DOWN_MS = 3000;

const int THRESHOLD = 10;

const int WIGGLE_TIME_MS = 120;
const int WIGGLE_COUNT = 6;

// Final upward movement for both
// magnetic and non-magnetic pucks

// Final 4-second rise is specified in runDataMission().

bool magneticDetected = false;

Servo servo;

// ==================================
// Overall Mission States
// ==================================

enum MissionState {

  RUN_NAV1,
  RUN_NAV2,
  RUN_NAV_TASK3,
  MISSION_DONE

};

MissionState missionState = RUN_NAV1;

// ==================================
// NAV1 States
// ==================================

enum Nav1State {

  NAV1_ALIGN,
  NAV1_DRIVE,
  NAV1_CORRECT_HEADING,
  NAV1_PRECISION,
  NAV1_DONE

};

Nav1State nav1State = NAV1_ALIGN;

// ==================================
// NAV2 Lane Definitions
// ==================================

enum Lane {

  LANE_LEFT = 0,
  LANE_MID = 1,
  LANE_RIGHT = 2

};

// ==================================
// NAV2 States
// ==================================

enum RobotState {

  STATE_ALIGN,

  STATE_DRIVE_TO_ROW1,

  STATE_TURN_SIDE,

  STATE_MOVE_SIDE,

  STATE_TURN_FORWARD,

  STATE_CHECK_OBSTACLE,

  STATE_DRIVE_TO_ROW2,

  STATE_DRIVE_TO_END,

  STATE_RECHECK_OBSTACLE,

  STATE_DONE

};

RobotState nav2State = STATE_ALIGN;

// ==================================
// NAV2 Variables
// ==================================

int nav2Case = 0;
bool caseAssigned = false;

int currentRow = 1;

int currentLane = LANE_MID;
int targetLane = LANE_MID;

float targetY = 0.0;
float sideHeading = 0.0;

bool movingLeft = false;

// ==================================
// Obstacle Detection History
// ==================================

bool laneBlocked[3] = {

  false,
  false,
  false

};

int laneOrder[3] = {

  LANE_LEFT,
  LANE_MID,
  LANE_RIGHT

};

int laneOrderIndex = 0;

// Number of available lane candidates

int laneOrderCount = 3;

// Second row entry detection

bool checkingRow2Entry = false;

// ==================================
// NAV3 States
// ==================================

enum Nav3State {

  NAV3_FORWARD,

  NAV3_TURN_SIDE,

  NAV3_MOVE_SIDE,

  NAV3_TURN_FINAL,

  NAV3_CONTINUE,

  NAV3_DONE

};

Nav3State nav3State = NAV3_FORWARD;

// ==================================
// Normalize Angle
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

  // Forward

  if (pwm > 0) {

    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);

    analogWrite(enablePin, pwm);
  }

  // Backward

  else if (pwm < 0) {

    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);

    analogWrite(enablePin, -pwm);
  }

  // Stop

  else {

    analogWrite(enablePin, 0);

    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
  }
}

// ==================================
// Differential Drive
// ==================================

void differentialDrive(
    int leftPWM,
    int rightPWM) {

  leftPWM = constrain(
    leftPWM, -255, 255
  );

  rightPWM = constrain(
    rightPWM, -255, 255
  );

  // Left wheels

  driveMotor(1, leftPWM);
  driveMotor(4, leftPWM);

  // Right wheels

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
// Rotation Control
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
// Ultrasonic Distance Measurement
// ==================================

float readObstacleDistance() {

  unsigned long duration;

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  duration = pulseIn(

    echoPin,
    HIGH,
    SENSOR_TIMEOUT

  );

  if (duration == 0) {

    return -1.0;

  }

  // Distance in centimeters

  float distance = duration * 0.0343 / 2.0;

  return distance;

}

// ==================================
// Obstacle Detection
// Row 1: 14 cm
// Row 2: 14 cm
// ==================================

bool obstacleDetected(float distance, float x) {

  float threshold;

  if (currentRow == 2 || x >= ROW2_START_X) {

    threshold = ROW2_OBSTACLE_THRESHOLD;

  } else {

    threshold = ROW1_OBSTACLE_THRESHOLD;

  }

  return !isnan(distance) &&
         distance > 0.0 &&
         distance <= threshold;

}

// ==================================
// Check Sensor Interval
// ==================================

bool sensorReady() {

  return !sensorHasRun ||

         millis() - lastSensorTime >=
         SENSOR_INTERVAL;

}

// ==================================
// Read Sensor and Update Timer
// ==================================

float updateObstacleDistance() {

    lastSensorTime = millis();

    sensorHasRun = true;

    float distance = readObstacleDistance();

    Enes100.print("Obstacle sensor reading: ");
    Enes100.println(distance);

    return distance;
}

// ==================================
// NAV2 Rotation Control
// ==================================

bool rotateToHeading(

    float target,
    float theta) {

  float err = angleError(target - theta);

  if (fabs(err) < NAV2_ANGLE_TOL) {

    tankStop();

    return true;

  }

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

  return false;

}

// ==================================
// NAV3 Rotation Control
// ==================================

bool rotateTo(
    float targetHeading,
    float theta) {

  float hErr =
      angleError(targetHeading - theta);

  if (fabs(hErr) <= NAV3_ANGLE_TOL) {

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
// NAV1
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

void startPrecision() {

    tankStop();

    driveTimerRunning = false;

    stableChecks = 0;

    precisionSucceeded = false;

    positionReached = false;

    precisionStartTime = millis();

    nav1State = NAV1_PRECISION;

    delay(SETTLE_TIME);
}

void runNav1() {

  if (nav1State == NAV1_DONE) {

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

 if (nav1State == NAV1_ALIGN) {

    if (y > 0.9565) {
        nav1Case = 1;
    } else {
        nav1Case = 2;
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

  switch (nav1Case) {

    case 1:

      // Case1 -> Case2

      targetHeading = CASE1_TO_CASE2_HEADING;
      finalHeading = CASE1_TO_CASE2_FINAL_HEADING;
      angleTol = ANGLE_TOL_CASE1;

      destX = NAV1_CASE2_X;
      destY = NAV1_CASE2_Y;

      break;

    case 2:

      // Case2 -> Case1

      targetHeading = CASE2_TO_CASE1_HEADING;
      finalHeading = CASE2_TO_CASE1_FINAL_HEADING;
      angleTol = ANGLE_TOL_CASE2;

      destX = NAV1_CASE1_X;
      destY = NAV1_CASE1_Y;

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

  if (nav1State == NAV1_ALIGN) {

    if (fabs(hErr) < angleTol) {

      tankStop();

      nav1State = NAV1_DRIVE;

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

  else if (nav1State == NAV1_DRIVE) {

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

      nav1State = NAV1_CORRECT_HEADING;

      return;
    }

    tankForward(FORWARD_SPEED);
  }

  // ==================================
  // STATE CORRECT HEADING
  // ==================================

  else if (nav1State == NAV1_CORRECT_HEADING) {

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

      nav1State = NAV1_DRIVE;

      driveTimerRunning = false;

      delay(200);

      return;
    }

    correctHeading(correctionError);
  }

  // ==================================
  // STATE PRECISION
  // ==================================

  else if (nav1State == NAV1_PRECISION) {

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

      nav1State = NAV1_DONE;

      return;
    }

    // ----------------------------------
    // Step 1: Correct XY Position
    // ----------------------------------

    // Lock XY position once reached
  if (!positionReached && dist <= ARRIVE_TOL) {

    positionReached = true;

    tankStop();
}

// Only correct XY before position is locked
  if (!positionReached && dist > ARRIVE_TOL) {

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

    float finalError = angleError(finalHeading - theta);

// Outside the maximum rotation range
    if (fabs(finalError) > FINAL_MAX_ANGLE) {

        stableChecks = 0;

        // Force the robot back toward the target heading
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

        delay(FINAL_MIN_PULSE);

        tankStop();

        delay(FINAL_SETTLE_TIME);

        return;
    }

// Within the normal stopping tolerance
    if (fabs(finalError) <= FINAL_ANGLE_TOL) {

        tankStop();

    } else {

        stableChecks = 0;

        // Small adjustments within the allowed range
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

        delay(FINAL_MIN_PULSE);

        tankStop();

        delay(FINAL_SETTLE_TIME);

        return;
    }

    // ----------------------------------
    // Step 3: Verify Position and Heading
    // ----------------------------------

    if (positionReached &&
          fabs(finalError) <= FINAL_ANGLE_TOL) {

      tankStop();

      stableChecks++;

      if (stableChecks >= REQUIRED_STABLE_CHECKS) {

        precisionSucceeded = true;

        nav1State = NAV1_DONE;

        return;
      }

      delay(SETTLE_TIME);

      return;
    }

    stableChecks = 0;
  }

  delay(60);
}

// ==================================
// DATA Mission: Wait and Check Hall
// ==================================

void missionWait(unsigned long ms) {

  unsigned long start = millis();

  while (millis() - start < ms) {

    int reading = analogRead(hallPin);

    if (reading < THRESHOLD) {

      magneticDetected = true;

    }

  }

}

// ==================================
// DATA Mission: Wiggle
// ==================================

void wiggle() {

  for (int i = 0; i < WIGGLE_COUNT; i++) {

    servo.write(115);

    missionWait(WIGGLE_TIME_MS);

    servo.write(65);

    missionWait(WIGGLE_TIME_MS);

  }

  servo.write(90);

}

// ==================================
// DATA Mission Main Function
// ==================================

void runDataMission() {

  // Keep the OTV stationary.

  tankStop();

  magneticDetected = false;

  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

  // Original startup pause

  missionWait(3000);

  servo.attach(SERVO_PIN, 500, 2400);

  // Move down

  servo.write(78);

  missionWait(DOWN_TIME_MS);

  // Stop and hold

  servo.write(90);

  missionWait(HOLD_DOWN_MS);

  // Move up

  servo.write(102);

  missionWait(UP_TIME_MS);

  // Stop and let the puck settle

  servo.write(90);

  missionWait(500);

  // Wiggle only if a magnet was detected

  if (magneticDetected) {

    wiggle();
    Enes100.println("Magnetic");

  }else{
    Enes100.println("Non-magnetic");
  }
  // NEW: Always move up for another 4 seconds

  servo.write(102);
  missionWait(4000);

  // ==================================
  // NEW: Servo Shutdown
  // ==================================

  servo.write(90);

  delay(300);

  servo.detach();

  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

  // ==================================
  // NEW: Ultrasonic Recovery
  // ==================================

  tankStop();

  // Reinitialize ultrasonic sensor pins.

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  digitalWrite(trigPin, LOW);

  // Allow hardware to settle.

  delay(5000);

  // Perform five warm-up measurements.
  // Discard all measurement results.

  for (int i = 0; i < 5; i++) {

    float distance = readObstacleDistance();

    Enes100.print("Recovery sensor reading: ");
    Enes100.println(distance);

    delay(100);
}

  // Reset ultrasonic measurement status.

  lastSensorTime = 0;
  sensorHasRun = false;

  // Mission finishes regardless of
  // whether a magnet was detected.

}

// ==================================
// NAV2: Determine Initial CASE
// ==================================

void assignCase(float x, float y) {

  float dx1 = x - CASE1_X;
  float dy1 = y - CASE1_Y;

  float dx2 = x - CASE2_X;
  float dy2 = y - CASE2_Y;

  float dist1 = sqrt(

    dx1 * dx1 + dy1 * dy1

  );

  float dist2 = sqrt(

    dx2 * dx2 + dy2 * dy2

  );

  if (dist1 <= dist2) {

    nav2Case = 1;

  } else {

    nav2Case = 2;

  }

  caseAssigned = true;

}

// ==================================
// NAV2: Get Target Y for Each Lane
// ==================================

float getLaneY(int lane) {

  if (currentRow == 1) {

    if (lane == LANE_LEFT) {

      return WP1_Y;

    } else if (lane == LANE_MID) {

      return MID2_Y;

    } else {

      return WP3_Y;

    }

  } else {

    if (lane == LANE_LEFT) {

      return WP2_Y;

    } else if (lane == LANE_MID) {

      return MID_Y;

    } else {

      return WP4_Y;

    }

  }

}

// ==================================
// NAV2: Identify Current Lane
// ==================================

int getCurrentLane(float y) {

  float distLeft = fabs(y - WP2_Y);
  float distMid = fabs(y - MID_Y);
  float distRight = fabs(y - WP4_Y);

  if (distLeft <= distMid &&
      distLeft <= distRight) {

    return LANE_LEFT;

  }

  if (distRight <= distMid &&
      distRight <= distLeft) {

    return LANE_RIGHT;

  }

  return LANE_MID;

}

// ==================================
// NAV2: Reset Obstacle History
// ==================================

void resetObstacleHistory() {

  laneBlocked[LANE_LEFT] = false;
  laneBlocked[LANE_MID] = false;
  laneBlocked[LANE_RIGHT] = false;

  laneOrderIndex = 0;
  laneOrderCount = 3;

  sensorHasRun = false;

  checkingRow2Entry = false;

}

// ==================================
// NAV2: Configure First Row Lane Order
// ==================================

void configureLaneOrder(int firstLane) {

  resetObstacleHistory();

  // Left -> Middle -> Right

  if (firstLane == LANE_LEFT) {

    laneOrder[0] = LANE_LEFT;
    laneOrder[1] = LANE_MID;
    laneOrder[2] = LANE_RIGHT;

  }

  // Right -> Middle -> Left

  else if (firstLane == LANE_RIGHT) {

    laneOrder[0] = LANE_RIGHT;
    laneOrder[1] = LANE_MID;
    laneOrder[2] = LANE_LEFT;

  }

  // Middle -> Left -> Right

  else {

    laneOrder[0] = LANE_MID;
    laneOrder[1] = LANE_LEFT;
    laneOrder[2] = LANE_RIGHT;

  }

}

// ==================================
// NAV2: Start Moving Toward a Waypoint
// ==================================

void startMoveToLane(

    int newLane,
    float currentY) {

  tankStop();

  targetLane = newLane;

  targetY = getLaneY(targetLane);

  // Already within target Y tolerance

  if (fabs(targetY - currentY) <= NAV2_Y_TOL) {

    currentLane = targetLane;

    nav2State = STATE_TURN_FORWARD;

    return;

  }

  // Target is on the left
  // Larger Y value

  if (targetY > currentY) {

    movingLeft = true;

    sideHeading = angleError(LEFT_HEADING);

  }

  // Target is on the right
  // Smaller Y value

  else {

    movingLeft = false;

    sideHeading = angleError(RIGHT_HEADING);

  }

  nav2State = STATE_TURN_SIDE;

}

// ==================================
// NAV2: Move to Next Available Lane
// No circular movement
// ==================================

void moveToNextLane(float currentY) {

  tankStop();

  // The second row entry position is not
  // necessarily an actual waypoint.

  if (checkingRow2Entry) {

    checkingRow2Entry = false;

    laneOrderIndex = 0;

  } else {

    // Mark the current waypoint as blocked.

    laneBlocked[currentLane] = true;

    laneOrderIndex++;

  }

  // Skip previously blocked waypoints.

  while (laneOrderIndex < laneOrderCount &&
         laneBlocked[laneOrder[laneOrderIndex]]) {

    laneOrderIndex++;

  }

  // All available waypoints have been checked.
  // Stop temporarily and recheck.

  if (laneOrderIndex >= laneOrderCount) {

    nav2State = STATE_RECHECK_OBSTACLE;

    return;

  }

  int nextLane = laneOrder[laneOrderIndex];

  startMoveToLane(nextLane, currentY);

}

// ==================================
// NAV2: Start First Row Navigation
// ==================================

void startFirstRow(float y) {

  currentRow = 1;

  // CASE1: WP1 -> MID2 -> WP3

  if (nav2Case == 1) {

    configureLaneOrder(LANE_LEFT);

    startMoveToLane(LANE_LEFT, y);

  }

  // CASE2: WP3 -> MID2 -> WP1

  else {

    configureLaneOrder(LANE_RIGHT);

    startMoveToLane(LANE_RIGHT, y);

  }

}

// ==================================
// NAV2: Start Second Row Navigation
//
// Check current position first.
// Do not move to a waypoint unless
// an obstacle is detected.
// ==================================

void startSecondRow(float y) {

  tankStop();

  currentRow = 2;

  resetObstacleHistory();

  checkingRow2Entry = true;

  currentLane = getCurrentLane(y);

  // Entering from the left side of MID:
  // Current position -> MID -> WP4 -> WP2

  if (y > MID_Y + NAV2_Y_TOL) {

    laneOrder[0] = LANE_MID;
    laneOrder[1] = LANE_RIGHT;
    laneOrder[2] = LANE_LEFT;

    laneOrderCount = 3;

  }

  // Entering from the right side of MID:
  // Current position -> MID -> WP2 -> WP4

  else if (y < MID_Y - NAV2_Y_TOL) {

    laneOrder[0] = LANE_MID;
    laneOrder[1] = LANE_LEFT;
    laneOrder[2] = LANE_RIGHT;

    laneOrderCount = 3;

  }

  // Entering near MID:
  // Current position -> WP2 -> WP4

  else {

    laneOrder[0] = LANE_LEFT;
    laneOrder[1] = LANE_RIGHT;

    laneOrderCount = 2;

  }

  // The current position has not yet
  // used any candidate waypoint.

  laneOrderIndex = -1;

  sensorHasRun = false;

  // Confirm forward heading before
  // checking the current position.

  nav2State = STATE_TURN_FORWARD;

}

// ==================================
// NAV2: Continue Forward After Clear Path
// ==================================

void continueForward() {

  // If the current position is a waypoint,
  // mark it as clear.

  if (!checkingRow2Entry) {

    laneBlocked[currentLane] = false;

  }

  if (currentRow == 1) {

    nav2State = STATE_DRIVE_TO_ROW2;

  } else {

    nav2State = STATE_DRIVE_TO_END;

  }

  tankForward(FORWARD_SPEED);

}

// ==================================
// NAV2 Main Function
// ==================================

void runNav2() {

  // ----------------------------------
  // NAV2 Completed
  // ----------------------------------

  if (nav2State == STATE_DONE) {

    tankStop();

    delay(60);

    return;

  }

  // ----------------------------------
  // Check Vision System
  // Temporary stop only
  // ----------------------------------

  bool markerOk = Enes100.isVisible();
  bool linkOk = Enes100.isConnected();

  if (!markerOk || !linkOk) {

    tankStop();

    sensorHasRun = false;

    if (nav2State == STATE_MOVE_SIDE) {

      nav2State = STATE_TURN_SIDE;

    }

    delay(60);

    return;

  }

  // ----------------------------------
  // Read Current Position
  // ----------------------------------

  float x = Enes100.getX();
  float y = Enes100.getY();
  float theta = Enes100.getTheta();

  // Temporary stop for invalid data

  if (isnan(x) ||
      isnan(y) ||
      isnan(theta)) {

    tankStop();

    sensorHasRun = false;

    if (nav2State == STATE_MOVE_SIDE) {

      nav2State = STATE_TURN_SIDE;

    }

    delay(60);

    return;

  }

  // ----------------------------------
  // NAV2 End Condition
  // ----------------------------------

  if (x >= NAV2_END_X) {

    tankStop();

    nav2State = STATE_DONE;

    return;

  }

  // ----------------------------------
  // Determine Initial CASE Only Once
  // ----------------------------------

  if (!caseAssigned) {

    assignCase(x, y);

  }

  // ==================================
  // STATE 1: Initial Alignment
  // ==================================

  if (nav2State == STATE_ALIGN) {

    if (rotateToHeading(

          TARGET_HEADING,
          theta)) {

      tankStop();

      nav2State = STATE_DRIVE_TO_ROW1;

      delay(200);

      return;

    }

  }

  // ==================================
  // STATE 2: Drive to First Row
  // ==================================

  else if (nav2State == STATE_DRIVE_TO_ROW1) {

    // Target X = 0.700
    // Stop when X >= 0.670

    if (x >= ROW1_TARGET_X - NAV2_X_TOL) {

      tankStop();

      delay(150);

      startFirstRow(y);

      return;

    }

    tankForward(FORWARD_SPEED);

  }

  // ==================================
  // STATE 3: Turn Left or Right
  // ==================================

  else if (nav2State == STATE_TURN_SIDE) {

    if (rotateToHeading(

          sideHeading,
          theta)) {

      tankStop();

      delay(150);

      nav2State = STATE_MOVE_SIDE;

      return;

    }

  }

  // ==================================
  // STATE 4: Move to Target Y
  // ==================================

  else if (nav2State == STATE_MOVE_SIDE) {

    bool arrived = false;

    // Moving left: Y increases

    if (movingLeft) {

      if (y >= targetY - NAV2_Y_TOL) {

        arrived = true;

      }

    }

    // Moving right: Y decreases

    else {

      if (y <= targetY + NAV2_Y_TOL) {

        arrived = true;

      }

    }

    if (arrived) {

      tankStop();

      currentLane = targetLane;

      // Reaching target Y is not enough.
      // The robot must return to 1.58 rad.

      nav2State = STATE_TURN_FORWARD;

      delay(150);

      return;

    }

    // No ultrasonic detection during
    // sideways navigation.

    tankForward(SIDE_SPEED);

  }

  // ==================================
  // STATE 5: Return to Main Heading
  // ==================================

  else if (nav2State == STATE_TURN_FORWARD) {

    if (rotateToHeading(

          TARGET_HEADING,
          theta)) {

      tankStop();

      sensorHasRun = false;

      nav2State = STATE_CHECK_OBSTACLE;

      // Allow the robot to settle.

      delay(200);

      return;

    }

  }

  // ==================================
  // STATE 6: Check Current Waypoint
  //
  // Confirm final heading after stopping.
  // Only then perform ultrasonic detection.
  // ==================================

  else if (nav2State == STATE_CHECK_OBSTACLE) {

    tankStop();

    // Confirm the actual heading again
    // after the robot has stopped.

    float headingErr = angleError(

      TARGET_HEADING - theta

    );

    // If the robot is not facing forward,
    // correct its heading before detection.

    if (fabs(headingErr) >= NAV2_ANGLE_TOL) {

      sensorHasRun = false;

      nav2State = STATE_TURN_FORWARD;

      return;

    }

    // The robot is now facing 1.58 rad
    // within the original angle tolerance.

    if (!sensorReady()) {

      delay(10);

      return;

    }

    float distObs = updateObstacleDistance();

    // Obstacle detected:
    // Move to the next available waypoint.

    if (obstacleDetected(distObs, x)) {

      moveToNextLane(y);

      return;

    }

    // No obstacle detected:
    // Continue forward immediately.
    // Do not move to another waypoint.

    continueForward();

    return;

  }

  // ==================================
  // STATE 7: Drive Toward Second Row
  // ==================================

  else if (nav2State == STATE_DRIVE_TO_ROW2) {

    // Target X = 1.710
    // Stop when X >= 1.700

    if (x >= ROW2_TARGET_X - ROW2_X_TOL) {

      tankStop();

      delay(150);

      // Check the current position first.

      startSecondRow(y);

      return;

    }

    // Original continuous ultrasonic
    // detection between the two rows.

    if (sensorReady()) {

      float distObs = updateObstacleDistance();

      if (obstacleDetected(distObs, x)) {

        tankStop();

        // Second row obstacle

        if (x >= ROW2_START_X) {

          startSecondRow(y);

        }

        // First row obstacle

        else {

          moveToNextLane(y);

        }

        return;

      }

    }

    tankForward(FORWARD_SPEED);

  }

  // ==================================
  // STATE 8: Drive Toward NAV2 End
  //
  // No ultrasonic detection after
  // passing the second row.
  //
  // Continue directly to X = 2.73.
  // ==================================

  else if (nav2State == STATE_DRIVE_TO_END) {

    tankForward(FORWARD_SPEED);

  }

  // ==================================
  // STATE 9: Recheck Obstacle
  //
  // No circular movement.
  // No permanent blocked nav2State.
  // ==================================

  else if (nav2State == STATE_RECHECK_OBSTACLE) {

    tankStop();

    // Confirm forward heading before
    // repeating ultrasonic detection.

    float headingErr = angleError(

      TARGET_HEADING - theta

    );

    if (fabs(headingErr) >= NAV2_ANGLE_TOL) {

      sensorHasRun = false;

      rotateToHeading(

        TARGET_HEADING,
        theta

      );

      delay(60);

      return;

    }

    // Recheck every 500 milliseconds.

    if (!sensorReady()) {

      delay(10);

      return;

    }

    float distObs = updateObstacleDistance();

    // Obstacle still detected:
    // Remain stopped and recheck.

    if (obstacleDetected(distObs, x)) {

      return;

    }

    // Path becomes clear:
    // Automatically continue forward.

    laneBlocked[currentLane] = false;

    continueForward();

    return;

  }

  delay(60);

}

// ==================================
// NAV3 Main Function
// ==================================

void runNavTask3() {

  // ----------------------------------
  // NAV3 Completed
  // ----------------------------------

  if (nav3State == NAV3_DONE) {

    tankStop();

    return;
  }

  // ----------------------------------
  // Temporary Localization Protection
  // ----------------------------------

  if (!Enes100.isConnected() ||
      !Enes100.isVisible()) {

    tankStop();

    return;
  }

  float x = Enes100.getX();
  float y = Enes100.getY();
  float theta = Enes100.getTheta();

  // ----------------------------------
  // Global Final Stop
  // ----------------------------------

  if (x >= FINAL_X) {

    tankStop();

    nav3State = NAV3_DONE;

    return;
  }

  // ==================================
  // NAV3 State Machine
  // ==================================

  switch (nav3State) {

    // --------------------------------
    // 1. Forward until X >= 2.73
    // --------------------------------

    case NAV3_FORWARD:

      if (x >= CHECK_X - X_TOL) {

        tankStop();

        // Check Y only once

        if (y > Y_CHECK) {

          nav3State = NAV3_TURN_SIDE;

        } else {

          nav3State = NAV3_CONTINUE;
        }

        return;
      }

      tankForward(SPEED);

      break;

    // --------------------------------
    // 2. Turn to -0.02 rad
    // --------------------------------

    case NAV3_TURN_SIDE:

      if (rotateTo(
            SIDE_HEADING,
            theta)) {

        tankStop();

        nav3State = NAV3_MOVE_SIDE;

        return;
      }

      break;

    // --------------------------------
    // 3. Move until Y <= 0.419
    // Target Y = 0.369
    // Tolerance = 0.05
    // --------------------------------

    case NAV3_MOVE_SIDE:

      if (y <= TARGET_Y + Y_TOL) {

        tankStop();

        nav3State = NAV3_TURN_FINAL;

        return;
      }

      tankForward(SPEED);

      break;

    // --------------------------------
    // 4. Turn to 1.538 rad
    // --------------------------------

    case NAV3_TURN_FINAL:

      if (rotateTo(
            FINAL_HEADING,
            theta)) {

        tankStop();

        nav3State = NAV3_CONTINUE;

        return;
      }

      break;

    // --------------------------------
    // 5. Continue Straight
    // --------------------------------

    case NAV3_CONTINUE:

      tankForward(SPEED);

      break;

    // --------------------------------
    // 6. Final Destination Reached
    // --------------------------------

    case NAV3_DONE:

      tankStop();

      return;
  }
}

// ==================================
// Setup
// ==================================

void setup() {

  setupMotors();

  // Initialize ultrasonic sensor

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  digitalWrite(trigPin, LOW);

  // Initialize ENES100 Vision System

  Enes100.begin(

    TEAM_NAME,
    MISSION_TYPE,
    ARUCO_MARKER_ID,
    ROOM

  );

  tankStop();

  delay(800);
}

// ==================================
// Main Loop
// NAV1 -> DATA Mission -> NAV2 -> NAV3
// ==================================

void loop() {

  switch (missionState) {

    // ==================================
    // First: Run NAV1
    // ==================================

    case RUN_NAV1:

      runNav1();

      if (nav1State == NAV1_DONE) {

        tankStop();

        // Execute DATA Mission once

        runDataMission();

        // Continue to NAV2 regardless
        // of physical mission success

        caseAssigned = false;

        nav2State = STATE_ALIGN;

        missionState = RUN_NAV2;
      }

      break;

    // ==================================
    // Second: Run NAV2
    // ==================================

    case RUN_NAV2:

      runNav2();

      if (nav2State == STATE_DONE) {

        tankStop();

        nav3State = NAV3_FORWARD;

        missionState = RUN_NAV_TASK3;
      }

      break;

    // ==================================
    // Third: Run NAV3
    // ==================================

    case RUN_NAV_TASK3:

      runNavTask3();

      if (nav3State == NAV3_DONE) {

        tankStop();

        missionState = MISSION_DONE;
      }

      break;

    // ==================================
    // All Navigation Completed
    // ==================================

    case MISSION_DONE:

      tankStop();

      break;
  }
}