// H-bridge 1, Motor A // front left
const int IN1 = 6;
const int IN2 = 12;
const int ENA = 5;

// H-bridge 1, Motor B // front right
const int IN3 = 4;
const int IN4 = 2;
const int ENB = 11;

// H-bridge 2, Motor C // back right
const int IN5 = 8;
const int IN6 = 7;
const int ENC = 10;

// H-bridge 2, Motor D // back left
const int IN7 = 9;
const int IN8 = 13;
const int ENDD = 3;   // renamed to avoid a clash with "END"

void setup() {
  int pins[] = {IN1, IN2, ENA, IN3, IN4, ENB, IN5, IN6, ENC, IN7, IN8, ENDD};
  for (int i = 0; i < 12; i++) pinMode(pins[i], OUTPUT);

  // Motor A 
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  analogWrite(ENA, 255);

  // Motor B 
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  analogWrite(ENB, 255);

  // Motor C 
  digitalWrite(IN5, LOW);
  digitalWrite(IN6, HIGH);
  analogWrite(ENC, 255);

  // Motor D 
  digitalWrite(IN7, LOW);
  digitalWrite(IN8, HIGH);
  analogWrite(ENDD, 255);
}

void loop() {
}