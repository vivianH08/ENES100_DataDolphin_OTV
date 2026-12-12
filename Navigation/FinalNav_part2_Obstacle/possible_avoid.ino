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

const float ROW1_OBSTACLE_THRESHOLD = 14.0;
const float ROW2_OBSTACLE_THRESHOLD = 14.0;

const unsigned long SENSOR_TIMEOUT = 30000UL;
const unsigned long SENSOR_INTERVAL = 500UL;

unsigned long lastSensorTime = 0;
bool sensorHasRun = false;

// ==================================
// Mission Parameters
// ==================================

const int hallPin = A2;
const int SERVO_PIN = A5;

const int DOWN_TIME_MS = 3000;
const int UP_TIME_MS = 3000;
const int HOLD_DOWN_MS = 3000;

const int THRESHOLD = 10;

const int WIGGLE_TIME_MS = 120;
const int WIGGLE_COUNT = 6;

bool magneticDetected = false;

Servo servo;

// ==================================
// Angle Control Parameters
// ==================================

const float ANGLE_TOL = 0.15;

const float KP = 1.2;
const float MAX_OMEGA = 5.5;
const float MIN_OMEGA = 0.7;

const int MIN_TURN_PWM = 200;

// ==================================
// Movement Parameters
// ==================================

const int FORWARD_SPEED = 255;
const int SIDE_SPEED = 255;

const float X_TOL = 0.03;
const float ROW2_X_TOL = 0.01;
const float Y_TOL = 0.02;

// ==================================
// Starting Positions
// ==================================

const float CASE1_X = 0.391;
const float CASE1_Y = 1.309;

const float CASE2_X = 0.256;
const float CASE2_Y = 0.787;

// ==================================
// First Row Waypoints
// ==================================

const float WP1_X = 0.700;
const float WP1_Y = 1.520;

const float MID2_X = 0.778;
const float MID2_Y = 0.913;

const float WP3_X = 0.700;
const float WP3_Y = 0.276;

// ==================================
// Second Row Waypoints
// ==================================

const float WP2_X = 1.714;
const float WP2_Y = 1.571;

const float MID_X = 1.724;
const float MID_Y = 0.905;

const float WP4_X = 1.660;
const float WP4_Y = 0.276;

// ==================================
// Navigation Parameters
// ==================================

const float ROW1_TARGET_X = 0.700;

const float ROW2_START_X = 1.60;

const float ROW2_TARGET_X = 1.710;

const float NAV2_END_X = 2.73;

// ==================================
// Heading Parameters
// ==================================

const float TARGET_HEADING = 1.58;

const float RIGHT_HEADING =
    TARGET_HEADING - PI / 2.0;

const float LEFT_HEADING =
    TARGET_HEADING + PI / 2.0;

// ==================================
// Lane Definitions
// ==================================

enum Lane {

  LANE_LEFT = 0,
  LANE_MID = 1,
  LANE_RIGHT = 2

};

// ==================================
// Robot States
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

RobotState state = STATE_ALIGN;

// ==================================
// Navigation Variables
// ==================================

int taskCase = 0;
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

int laneOrderCount = 3;

bool checkingRow2Entry = false;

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
// Original function unchanged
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
// Mission Wait
// Keep checking the Hall sensor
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
// Original Mission Wiggle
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
// Mission
// Runs once before NAV2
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
// Determine Initial CASE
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

    taskCase = 1;

  } else {

    taskCase = 2;

  }

  caseAssigned = true;

}

// ==================================
// Rotate to Target Heading
// ==================================

bool rotateToHeading(

    float target,
    float theta) {

  float err = angleError(target - theta);

  if (fabs(err) < ANGLE_TOL) {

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
// Get Target Y for Each Lane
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
// Identify Current Lane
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
// Reset Obstacle History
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
// Configure First Row Lane Order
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
// Start Moving Toward a Waypoint
// ==================================

void startMoveToLane(

    int newLane,
    float currentY) {

  tankStop();

  targetLane = newLane;

  targetY = getLaneY(targetLane);

  // Already within target Y tolerance

  if (fabs(targetY - currentY) <= Y_TOL) {

    currentLane = targetLane;

    state = STATE_TURN_FORWARD;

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

  state = STATE_TURN_SIDE;

}

// ==================================
// Move to Next Available Lane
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

    state = STATE_RECHECK_OBSTACLE;

    return;

  }

  int nextLane = laneOrder[laneOrderIndex];

  startMoveToLane(nextLane, currentY);

}

// ==================================
// Start First Row Navigation
// ==================================

void startFirstRow(float y) {

  currentRow = 1;

  // CASE1: WP1 -> MID2 -> WP3

  if (taskCase == 1) {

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
// Start Second Row Navigation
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

  if (y > MID_Y + Y_TOL) {

    laneOrder[0] = LANE_MID;
    laneOrder[1] = LANE_RIGHT;
    laneOrder[2] = LANE_LEFT;

    laneOrderCount = 3;

  }

  // Entering from the right side of MID:
  // Current position -> MID -> WP2 -> WP4

  else if (y < MID_Y - Y_TOL) {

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

  state = STATE_TURN_FORWARD;

}

// ==================================
// Continue Forward After Clear Path
// ==================================

void continueForward() {

  // If the current position is a waypoint,
  // mark it as clear.

  if (!checkingRow2Entry) {

    laneBlocked[currentLane] = false;

  }

  if (currentRow == 1) {

    state = STATE_DRIVE_TO_ROW2;

  } else {

    state = STATE_DRIVE_TO_END;

  }

  tankForward(FORWARD_SPEED);

}

// ==================================
// Setup
// ==================================

void setup() {

  setupMotors();

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  digitalWrite(trigPin, LOW);

  Enes100.begin(

    TEAM_NAME,
    MISSION_TYPE,
    ARUCO_MARKER_ID,
    ROOM

  );

  tankStop();

  delay(800);

  // ==================================
  // NEW: Run Mission once
  // ==================================

  runDataMission();

  // NAV2 starts after Mission and
  // ultrasonic recovery are completed.

}

// ==================================
// Main Loop
// Original NAV2 logic unchanged
// ==================================

void loop() {

  // ----------------------------------
  // NAV2 Completed
  // ----------------------------------

  if (state == STATE_DONE) {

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

    if (state == STATE_MOVE_SIDE) {

      state = STATE_TURN_SIDE;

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

    if (state == STATE_MOVE_SIDE) {

      state = STATE_TURN_SIDE;

    }

    delay(60);

    return;

  }

  // ----------------------------------
  // NAV2 End Condition
  // ----------------------------------

  if (x >= NAV2_END_X) {

    tankStop();

    state = STATE_DONE;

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

  if (state == STATE_ALIGN) {

    if (rotateToHeading(

          TARGET_HEADING,
          theta)) {

      tankStop();

      state = STATE_DRIVE_TO_ROW1;

      delay(200);

      return;

    }

  }

  // ==================================
  // STATE 2: Drive to First Row
  // ==================================

  else if (state == STATE_DRIVE_TO_ROW1) {

    // Target X = 0.700
    // Stop when X >= 0.670

    if (x >= ROW1_TARGET_X - X_TOL) {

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

  else if (state == STATE_TURN_SIDE) {

    if (rotateToHeading(

          sideHeading,
          theta)) {

      tankStop();

      delay(150);

      state = STATE_MOVE_SIDE;

      return;

    }

  }

  // ==================================
  // STATE 4: Move to Target Y
  // ==================================

  else if (state == STATE_MOVE_SIDE) {

    bool arrived = false;

    // Moving left: Y increases

    if (movingLeft) {

      if (y >= targetY - Y_TOL) {

        arrived = true;

      }

    }

    // Moving right: Y decreases

    else {

      if (y <= targetY + Y_TOL) {

        arrived = true;

      }

    }

    if (arrived) {

      tankStop();

      currentLane = targetLane;

      // Reaching target Y is not enough.
      // The robot must return to 1.58 rad.

      state = STATE_TURN_FORWARD;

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

  else if (state == STATE_TURN_FORWARD) {

    if (rotateToHeading(

          TARGET_HEADING,
          theta)) {

      tankStop();

      sensorHasRun = false;

      state = STATE_CHECK_OBSTACLE;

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

  else if (state == STATE_CHECK_OBSTACLE) {

    tankStop();

    // Confirm the actual heading again
    // after the robot has stopped.

    float headingErr = angleError(

      TARGET_HEADING - theta

    );

    // If the robot is not facing forward,
    // correct its heading before detection.

    if (fabs(headingErr) >= ANGLE_TOL) {

      sensorHasRun = false;

      state = STATE_TURN_FORWARD;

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

  else if (state == STATE_DRIVE_TO_ROW2) {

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

  else if (state == STATE_DRIVE_TO_END) {

    tankForward(FORWARD_SPEED);

  }

  // ==================================
  // STATE 9: Recheck Obstacle
  //
  // No circular movement.
  // No permanent blocked state.
  // ==================================

  else if (state == STATE_RECHECK_OBSTACLE) {

    tankStop();

    // Confirm forward heading before
    // repeating ultrasonic detection.

    float headingErr = angleError(

      TARGET_HEADING - theta

    );

    if (fabs(headingErr) >= ANGLE_TOL) {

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