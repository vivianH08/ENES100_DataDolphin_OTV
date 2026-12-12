#include <Servo.h>

const int hallPin   = A2;
const int SERVO_PIN = A5;

const int DOWN_TIME_MS = 2300;
const int UP_TIME_MS   = 3000;
const int HOLD_DOWN_MS = 3000;   // stays down for 3 seconds

const int THRESHOLD = 10;        // below this = magnet

const int WIGGLE_TIME_MS = 120;
const int WIGGLE_COUNT   = 6;

bool magneticDetected = false;   // latches true if a magnet is seen at any time

Servo servo;

// Replaces delay(): waits, but keeps checking the hall sensor the whole time
void wait(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    int reading = analogRead(hallPin);
    if (reading < THRESHOLD) {
      magneticDetected = true;
    }
  }
}

void wiggle() {
  for (int i = 0; i < WIGGLE_COUNT; i++) {
    servo.write(115);   // up
    wait(WIGGLE_TIME_MS);
    servo.write(65);    // down
    wait(WIGGLE_TIME_MS);
  }
  servo.write(90);      // stop
}

void setup() {
  Serial.begin(9600);

  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);

  wait(3000);   // startup pause

  servo.attach(SERVO_PIN, 500, 2400);

  servo.write(78);          // down
  wait(DOWN_TIME_MS);

  servo.write(90);          // stop and hold
  wait(HOLD_DOWN_MS);

  servo.write(102);         // up
  wait(UP_TIME_MS);

  servo.write(90);          // stop
  wait(500);                // let the puck settle, still checking

  if (magneticDetected) {
    Serial.println("Magnetic puck!");
    wiggle();
  } else {
    Serial.println("Not magnetic.");
  }

  servo.detach();

  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
}

void loop() {
  // Runs once only
}