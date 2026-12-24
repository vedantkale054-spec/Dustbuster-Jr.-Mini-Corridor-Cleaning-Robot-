# Dustbuster-Jr.-Mini-Corridor-Cleaning-Robot-
 DustBuster Jr. is an automated floor-cleaning robot built with an Arduino UNO. It uses dual IR sensors to follow a set path, an ultrasonic sensor to detect and bypass obstacles, two BO drive motors via a motor driver, two DC motors driving dual front brushes, and a rear servo motor with a microfiber pad for sweeping.

 #include <Servo.h>

// Set to 1 to print distance readings in Serial Monitor (9600 baud)
#define DEBUG_SERIAL 1

// --- Pin Definitions ---
// L298N Motor Driver
const int ENA = 5;   // PWM speed control for Left Motor
const int ENB = 6;   // PWM speed control for Right Motor
const int IN1 = 7;   // Left Motor
const int IN2 = 8;   // Left Motor
const int IN3 = 9;   // Right Motor
const int IN4 = 10;  // Right Motor

// Sweeping Servo Motor
const int servoPin = 11;

// Fixed Front-Facing Ultrasonic Sensor
const int trigPin = 12;
const int echoPin = 13;

// IR Sensors (Line Following)
const int irLeft = 2;   // IR sensor 1 (left)
const int irRight = 3;  // IR sensor 2 (right)

// --- Startup & Tuning Settings ---
const unsigned long startupDelay = 5000;      // 5-second delay before starting
const unsigned long obstacleStopDelay = 3000; // 3-second stop when an obstacle is detected
const int baseSpeed = 140;                    // Normal line-following speed (0-255)
const int turnSpeed = 140;                    // Turning speed (0-255)
const int searchSpeed = 110;                  // Slower speed when searching back for the line
const int stopDistance = 15;                  // Distance (cm) to trigger obstacle bypass

// Obstacle detection filtering
const int NO_ECHO = 999;          // Value returned when no echo is received
const int samplesPerCheck = 3;    // Number of readings per check
const int requiredHits = 2;       // Readings (out of samplesPerCheck) that must be "close"

// Timed Detour Settings (Tune for your floor & 14.8V battery pack)
const int turn90Time = 450;    // Time (ms) to turn ~90 degrees
const int bypassWidth = 650;   // Time (ms) to drive sideways past the obstacle
const int bypassLength = 850;  // Time (ms) to drive forward past the obstacle

// --- Non-Blocking 90° Sweeping Servo Settings ---
Servo sweepServo;
int sweepAngle = 45;
int sweepDir = 2;                    // Degrees per step (increase for faster sweep)
const int sweepMin = 45;             // Left limit (45° to 135° = 90° arc)
const int sweepMax = 135;            // Right limit
const int sweepInterval = 20;        // Time (ms) between each step
unsigned long lastSweepTime = 0;

void setup() {
#if DEBUG_SERIAL
  Serial.begin(9600);
#endif

  // 1. Set all pin modes
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);

  pinMode(irLeft, INPUT);
  pinMode(irRight, INPUT);

  // 2. Keep everything stopped and centered for the 5-second positioning window
  stopMotors();

  sweepServo.attach(servoPin);
  sweepServo.write(90);        // Hold servo at center (90°)

  delay(startupDelay);         // Wait 5 seconds so you can place the car properly

  // 3. After 5 seconds: move servo to sweep start angle
  sweepServo.write(sweepAngle);
}

void loop() {
  // 1. Check fixed ultrasonic sensor for an obstacle ahead (filtered)
  if (obstacleAhead()) {
    avoidObstacleAndReturn();
    return;
  }

  // 2. Read IR sensors (Black line = HIGH, White floor = LOW)
  int leftState = digitalRead(irLeft);
  int rightState = digitalRead(irRight);

  if (leftState == LOW && rightState == LOW) {
    updateSweepServo();
    moveForward(baseSpeed);
  }
  else if (leftState == HIGH && rightState == LOW) {
    updateSweepServo();
    turnLeft(turnSpeed);
  }
  else if (leftState == LOW && rightState == HIGH) {
    updateSweepServo();
    turnRight(turnSpeed);
  }
  else {
    // Both sensors on black: stop drive motors AND pause servo sweeping
    stopMotors();
    if (sweepServo.attached()) {
      sweepServo.detach(); // Completely stops PWM signal to servo
    }
  }
}

// --- Non-Blocking Helper Functions ---

// Keeps the servo sweeping smoothly during any delay
void smartDelay(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    updateSweepServo();
  }
}

void updateSweepServo() {
  // Re-attach servo automatically when moving again after a black-surface stop
  if (!sweepServo.attached()) {
    sweepServo.attach(servoPin);
  }

  if (millis() - lastSweepTime >= sweepInterval) {
    lastSweepTime = millis();
    sweepAngle += sweepDir;

    if (sweepAngle >= sweepMax) {
      sweepAngle = sweepMax;
      sweepDir = -abs(sweepDir); // Reverse direction
    } else if (sweepAngle <= sweepMin) {
      sweepAngle = sweepMin;
      sweepDir = abs(sweepDir);  // Reverse direction
    }
    sweepServo.write(sweepAngle);
  }
}

// --- Obstacle Avoidance & Return to Line (Right-Side Bypass) ---

void avoidObstacleAndReturn() {
  stopMotors();
  smartDelay(obstacleStopDelay); // Stop for 3 seconds before bypassing

  // 1. Turn Right ~90 deg
  turnRight(turnSpeed);
  smartDelay(turn90Time);
  stopMotors();
  smartDelay(150);

  // 2. Drive sideways past obstacle width
  moveForward(baseSpeed);
  smartDelay(bypassWidth);
  stopMotors();
  smartDelay(150);

  // 3. Turn Left ~90 deg to face forward again
  turnLeft(turnSpeed);
  smartDelay(turn90Time);
  stopMotors();
  smartDelay(150);

  // 4. Drive past obstacle length
  moveForward(baseSpeed);
  smartDelay(bypassLength);
  stopMotors();
  smartDelay(150);

  // 5. Turn Left ~90 deg back toward the line
  turnLeft(turnSpeed);
  smartDelay(turn90Time);
  stopMotors();
  smartDelay(150);

  // 6. Drive slowly until either IR sensor finds the black line again
  moveForward(searchSpeed);
  unsigned long startTime = millis();
  while (digitalRead(irLeft) == LOW && digitalRead(irRight) == LOW) {
    updateSweepServo();
    if (millis() - startTime > 3000) break; // Safety timeout (3 sec)
  }

  // 7. Re-align onto the line direction
  turnRight(turnSpeed);
  smartDelay(turn90Time / 2);
  stopMotors();
}

// --- Sensor Functions ---

// Single ultrasonic reading in cm. Returns NO_ECHO (999) if no echo was received.
int getDistance() {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, 30000);
  if (duration == 0) return NO_ECHO;       // timeout = nothing close (or bad read)
  return (int)(duration * 0.034 / 2);
}

// Takes several readings and confirms an obstacle only if enough are close.
bool obstacleAhead() {
  int hits = 0;
  for (int i = 0; i < samplesPerCheck; i++) {
    int d = getDistance();

#if DEBUG_SERIAL
    Serial.print("Dist: ");
    Serial.println(d);
#endif

    if (d > 0 && d <= stopDistance) hits++;
    delay(10); // let echoes die down between pings
  }
  return hits >= requiredHits;
}

// --- Motor Functions (REVERSED POLARITY) ---

void moveForward(int speedVal) {
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void turnLeft(int speedVal) {
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
  digitalWrite(IN1, HIGH);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
}

void turnRight(int speedVal) {
  analogWrite(ENA, speedVal);
  analogWrite(ENB, speedVal);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH);
  digitalWrite(IN4, LOW);
}

void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
}
