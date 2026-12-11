#include <Servo.h>
#include <avr/wdt.h>

// ==========================================
// 1. CONFIGURATION
// ==========================================
const int SERVO_PIN = 3;
const int TRIG_PIN  = 9;
const int ECHO_PIN  = 10;

const int MIN_ANGLE = 0;
const int MAX_ANGLE = 180;
const int STEP_DEG  = 1;

const unsigned long STEP_INTERVAL_MS = 35;
const unsigned long US_TIMEOUT_US    = 25000; // 25 ms max (safe under 250 ms WDT)

// ==========================================
// 2. DATA STRUCTURES
// ==========================================
struct ScanReading
{
  int angle;
  float distanceCm;
};

// ==========================================
// 3. SERVO MODULE
// ==========================================
Servo scanServo;

void initServoModule()
{
  scanServo.attach(SERVO_PIN);
  scanServo.write(MIN_ANGLE);
}

void setServoAngle(int angle)
{
  scanServo.write(constrain(angle, MIN_ANGLE, MAX_ANGLE));
}

// ==========================================
// 4. ULTRASONIC SENSOR MODULE (HC-SR04)
// ==========================================
void initUltrasonicModule()
{
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
}

float readUltrasonicCm()
{
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, US_TIMEOUT_US);

  if (duration == 0)
  {
    return -1.0;
  }

  return (duration * 0.0343) / 2.0;
}

// ==========================================
// 5. TELEMETRY MODULE
// ==========================================
void initTelemetryModule()
{
  Serial.begin(115200);
  Serial.println("angle_deg,distance_cm");
}

void publishReading(const ScanReading &data)
{
  Serial.print(data.angle);
  Serial.print(",");
  Serial.println(data.distanceCm, 1);
}

// ==========================================
// 6. SCANNER CONTROLLER
// ==========================================
int currentAngle = MIN_ANGLE;
int scanDirection = 1;
unsigned long lastStepTime = 0;

void updateScanner()
{
  unsigned long now = millis();
  if (now - lastStepTime < STEP_INTERVAL_MS)
  {
    return;
  }
  lastStepTime = now;

  ScanReading reading;
  reading.angle = currentAngle;
  reading.distanceCm = readUltrasonicCm();

  publishReading(reading);

  currentAngle += (scanDirection * STEP_DEG);

  if (currentAngle >= MAX_ANGLE)
  {
    currentAngle = MAX_ANGLE;
    scanDirection = -1;
  }
  else if (currentAngle <= MIN_ANGLE)
  {
    currentAngle = MIN_ANGLE;
    scanDirection = 1;
  }

  setServoAngle(currentAngle);
}

// ==========================================
// 7. MAIN ENTRY POINTS
// ==========================================
void setup()
{
  wdt_disable(); // Clear WDT immediately on boot

  initTelemetryModule();
  initServoModule();
  initUltrasonicModule();

  delay(500); // Wait for servo to reach 0 deg before enabling WDT
  lastStepTime = millis();

  wdt_enable(WDTO_250MS);
}

void loop()
{
  wdt_reset(); // Feed the watchdog every cycle
  updateScanner();
}
