
const int trigPin = A0;
const int echoPin = A1;

const float OBSTACLE_THRESHOLD = 35.0;

unsigned long duration;
float distance;

void setup() {

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  digitalWrite(trigPin, LOW);

  Serial.begin(9600);

  Serial.println("Ultrasonic Sensor Test Started");
}

void loop() {

  // Send ultrasonic pulse
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);

  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);

  digitalWrite(trigPin, LOW);

  // Receive echo signal
  duration = pulseIn(echoPin, HIGH, 30000UL);

  if (duration == 0) {

    Serial.println("Sensor Error: No Echo Received");

  } else {

    // Calculate distance in centimeters
    distance = duration * 0.0343 / 2.0;

    Serial.print("Distance: ");
    Serial.print(distance, 2);
    Serial.print(" cm");

    // Check for obstacles within 35 cm
    if (distance <= OBSTACLE_THRESHOLD) {

      Serial.println(" | Obstacle Detected!");

    } else {

      Serial.println(" | Path Clear!");
    }
  }

  delay(500);
}
