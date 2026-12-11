#include <Servo.h>

Servo myServo;
const int servoPin = 3;

void setup() {
  myServo.attach(servoPin);
}

void loop() {
  myServo.write(0);    // Move to 0 degrees
  delay(1000);         // Wait 1 second

  myServo.write(90);   // Move to 90 degrees (center)
  delay(1000);         // Wait 1 second

  myServo.write(180);  // Move to 180 degrees
  delay(1000);         // Wait 1 second

  myServo.write(90);   // Move to 90 degrees (center)
  delay(1000);         // Wait 1 second
}
