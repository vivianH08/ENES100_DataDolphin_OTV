#include <Enes100.h>

const char* TEAM_NAME = "Data dolphin";
const byte MISSION_TYPE = DATA;
const int ARUCO_MARKER_ID = 92;
const int ROOM = 1120;

void setup() {
  Serial.begin(115200); 
  Enes100.begin(TEAM_NAME, MISSION_TYPE, ARUCO_MARKER_ID, ROOM);


  //send information
  Enes100.println("Data dolphin connected");
}

void loop() {
  //receive data
  float x = Enes100.getX();
  float y = Enes100.getY();
  float theta = Enes100.getTheta();
  bool markerVisible = Enes100.isVisible();
  bool wifiConnected = Enes100.isConnected();

  if (wifiConnected && markerVisible) {
    //local serial for test
    Serial.print("X: ");
    Serial.print(x,3);
    Serial.print(" m | Y: ");
    Serial.print(y,3);
    Serial.print(" m | Theta: ");
    Serial.print(theta,3);
    Serial.println(" rad");

    //send data
    Enes100.print("OTV_LOC,");
    Enes100.print(x);
    Enes100.print(",");
    Enes100.print(y);
    Enes100.print(",");
    Enes100.println(theta);

    //Enes100.mission(CYCLE, 7);
    //Enes100.mission(MAGNETISM, NOT_MAGNETIC);
  }
  else {
    Serial.println("Marker lost or WiFi disconnected");
    Enes100.println("Marker Not Visible");
  }

  delay(100);
}
