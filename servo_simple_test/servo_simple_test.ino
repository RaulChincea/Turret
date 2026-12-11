#include <Servo.h>

Servo myServo;
const int servoPin = 3;

void setup()
{
  Serial.begin(9600);
  Serial.println("Enter an angle (0-180), or anything else to stop:");
}

bool isAllDigits(const String &s)
{
  if (s.length() == 0)
  {
    return false;
  }

  for (unsigned int i = 0; i < s.length(); i++)
  {
    if (!isDigit(s.charAt(i)))
    {
      return false;
    }
  }

  return true;
}

void loop()
{
  if (Serial.available() > 0)
  {
    String input = Serial.readStringUntil('\n');
    input.trim(); // Remove spaces and \r

    if (input.length() == 0)
    {
      return; // Ignore empty lines
    }

    if (isAllDigits(input))
    {
      int angle = input.toInt();
      if (angle >= 0 && angle <= 180)
      {
        if (!myServo.attached())
        {
          myServo.attach(servoPin);
        }
        myServo.write(angle);
        Serial.print("Moved to: ");
        Serial.println(angle);
        return;
      }
    }

    // Any non-numeric or out-of-range input stops the servo
    if (myServo.attached())
    {
      myServo.detach();
    }
    Serial.println("Servo stopped (detached).");
  }
}
