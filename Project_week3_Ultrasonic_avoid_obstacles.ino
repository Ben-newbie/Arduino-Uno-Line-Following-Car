#include <LiquidCrystal.h>

/*
  Line follower with encoder distance and ultrasonic obstacle stopping.
  SELECT starts the run. The three line sensors steer the car, the encoder
  estimates distance, and the HC-SR04 pauses the motors for nearby obstacles.
*/

// For an Arduino Uno/Nano (ATmega328P) and the supplied LCD shield.
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);


// The LCD keypad shield reads all five buttons through A0.
const byte keypadPin = A0;
const int selectMin = 600;
const int selectMax = 800;
const unsigned long debounceInterval = 50;

// L298N directional control pins, in the style of your original sketch.
#define in1 A1  // Motor channel A, direction 1
#define in2 A2  // Motor channel A, direction 2
#define in3 A3  // Motor channel B, direction 1
#define in4 A4  // Motor channel B, direction 2
// Fit the L298N ENA and ENB jumpers; direction pins control both motors.

// Only the left encoder is used; D12 remains available with the shield.
#define leftEncoderPin 12

// The three line sensors use the available digital pins D2, D3, and D11.
#define leftLineSensor 2
#define middleLineSensor 3
#define rightLineSensor 11

// HC-SR04 ultrasonic sensor: TRIG is wired to A5, ECHO to D13.
#define ultrasonicTrigPin A5
#define ultrasonicEchoPin 13
const float obstacleStopDistanceCm = 15.0; // Stop when an obstacle is closer than this.
const unsigned long ultrasonicIntervalMs = 60; // Allow the previous echo to finish.
float ultrasonicDistanceCm = -1.0; // -1 means no valid echo has been received yet.
unsigned long lastUltrasonicRead = 0;

#define leftBlackSignal LOW   // Black LOW, white HIGH.
#define middleBlackSignal HIGH // Black HIGH, white LOW; verify with track surfaces.
#define rightBlackSignal LOW  // Veroboard sensor: black LOW, white HIGH.

// Measure these on your robot and replace the example values.
const float wheelDiameterCm = 7;
const float leftPulsesPerWheelRevolution = 20.0;
const unsigned long lineSearchMs = 2000; // Allow a sharp turn more time to reacquire the line.
int lastTurnDirection = 0; // -1 left, 1 right, 0 no known direction.
bool searching = false;
unsigned long searchStart = 0;
bool turnInProgress = false;
bool turnTimedOut = false;

const unsigned long displayInterval = 1000;
unsigned long startTime;
unsigned long finishedElapsed = 0;
unsigned long lastDisplayUpdate = 0;
bool isRunning = false;
bool hasRun = false;
bool lastSelectReading = false;
bool selectPressed = false;
unsigned long lastSelectChange = 0;

// The D12 encoder is sampled in loop.
unsigned long leftPulses = 0;
bool previousEncoderState = HIGH;

// With both enable jumpers fitted, LOW/LOW stops each motor channel.
// Stop briefly before a direction change to avoid reversing under power.
void driveMotors(int leftDirection, int rightDirection) {
  static int previousLeft = 0;
  static int previousRight = 0;
  if (leftDirection == previousLeft && rightDirection == previousRight) return;
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
  if (previousLeft != 0 || previousRight != 0) delay(5);
  digitalWrite(in1, rightDirection > 0 ? HIGH : LOW);
  digitalWrite(in2, rightDirection < 0 ? HIGH : LOW);
  digitalWrite(in3, leftDirection < 0 ? HIGH : LOW);
  digitalWrite(in4, leftDirection > 0 ? HIGH : LOW);
  previousLeft = leftDirection;
  previousRight = rightDirection;
}

void startAutomaticRun(unsigned long now) {
  // Clear per-run counters and sensor state before starting the next run.
  leftPulses = 0;
  startTime = now;
  finishedElapsed = 0;
  lastTurnDirection = 0;
  searching = false;
  turnInProgress = false;
  turnTimedOut = false;
  ultrasonicDistanceCm = -1.0;
  lastUltrasonicRead = now - ultrasonicIntervalMs;
  lastDisplayUpdate = now - displayInterval;
  isRunning = true;
  hasRun = true;
  lcd.clear();
  lcd.print("Auto mode");
}

void setup() {
  lcd.begin(16, 2);

  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  // Internal pull-up suits a common open-collector encoder output.
  pinMode(leftEncoderPin, INPUT_PULLUP);
  previousEncoderState = digitalRead(leftEncoderPin);

  pinMode(leftLineSensor, INPUT);
  pinMode(middleLineSensor, INPUT);
  pinMode(rightLineSensor, INPUT);
  pinMode(ultrasonicTrigPin, OUTPUT);
  pinMode(ultrasonicEchoPin, INPUT);
  digitalWrite(ultrasonicTrigPin, LOW);


  // Keep both motors stopped until Select is pressed.
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
  lcd.print("Press SELECT");
  lcd.setCursor(0, 1);
  lcd.print("to start");
}

void loop() {
  unsigned long now = millis();

  // Refresh the ultrasonic range periodically. A zero pulse means no echo.
  if (now - lastUltrasonicRead >= ultrasonicIntervalMs) {
    lastUltrasonicRead = now;
    digitalWrite(ultrasonicTrigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(ultrasonicTrigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(ultrasonicTrigPin, LOW);
    unsigned long echoDuration = pulseIn(ultrasonicEchoPin, HIGH, 25000UL);
    // Sound travels to the obstacle and back, so divide the measured distance by two.
    ultrasonicDistanceCm = echoDuration == 0 ? -1.0 : echoDuration * 0.0343 / 2.0;
  }

  // Count each LOW-to-HIGH encoder transition on D12.
  bool encoderState = digitalRead(leftEncoderPin);
  if (encoderState == HIGH && previousEncoderState == LOW) leftPulses++;
  previousEncoderState = encoderState;

  int keypadValue = analogRead(keypadPin);
  bool selectReading = keypadValue >= selectMin && keypadValue < selectMax;
  if (selectReading != lastSelectReading) {
    lastSelectChange = now;
    lastSelectReading = selectReading;
  }
  if (now - lastSelectChange >= debounceInterval && selectReading != selectPressed) {
    selectPressed = selectReading;
    if (selectPressed && !isRunning) startAutomaticRun(now);

  }
  unsigned long elapsed = now - startTime;

  if (isRunning) {
    // Pause the motors for a close obstacle; resume line following after it clears.
    if (ultrasonicDistanceCm > 0 && ultrasonicDistanceCm < obstacleStopDistanceCm) {
      searching = false;
      driveMotors(0, 0);
    } else {
    // Convert each sensor's electrical signal into a black/white decision.
    bool leftBlack = digitalRead(leftLineSensor) == leftBlackSignal;
    bool middleBlack = digitalRead(middleLineSensor) == middleBlackSignal;
    bool rightBlack = digitalRead(rightLineSensor) == rightBlackSignal;
    if (leftBlack && middleBlack && rightBlack) {
      // The black finish marker must cover all three sensors.
      finishedElapsed = now - startTime;
      driveMotors(0, 0);
      isRunning = false;
      lastDisplayUpdate = now - displayInterval; // Show the final time now.
    } else if (turnInProgress) {
      // Keep the pivot active through temporary sensor loss; finish when the
      // center sensor finds the new line. The timeout prevents endless spinning.
      if (middleBlack) {
        turnInProgress = false;
        searching = false;
        lastTurnDirection = 0;
        driveMotors(1, 1);
      } else if (now - searchStart < lineSearchMs) {
        driveMotors(lastTurnDirection, -lastTurnDirection);
      } else {
        turnInProgress = false;
        turnTimedOut = true;
        driveMotors(0, 0);
      }
    } else if (turnTimedOut) {
      // Avoid restarting the same failed turn every loop; wait for center line.
      if (middleBlack) {
        turnTimedOut = false;
        lastTurnDirection = 0;
        driveMotors(1, 1);
      } else {
        driveMotors(0, 0);
      }
    } else if (leftBlack && rightBlack) {
      // Both outer sensors see black: direction is ambiguous.
      searching = false;
      driveMotors(0, 0); // Both motors stop
    } else if (leftBlack && !middleBlack) { // Start a left pivot when center loses the line.
      searching = false;
      lastTurnDirection = -1;
      turnInProgress = true;
      turnTimedOut = false;
      searchStart = now;
      driveMotors(-1, 1); // Left motors reverse and right motors formward to perform left turn
    } else if (rightBlack && !middleBlack) { // Start a right pivot when center loses the line.
      searching = false;
      lastTurnDirection = 1;
      turnInProgress = true;
      turnTimedOut = false;
      searchStart = now;
      driveMotors(1, -1); // Left motors move forward and right motors reverse to perform right turn
    } else if (middleBlack) { // Middle sensor detects black
      searching = false;
      lastTurnDirection = 0;
      driveMotors(1, 1); // Both left and right motors move forward
    } else {
      // All white: search briefly in the last known turn direction.
      if (!searching) {
        searching = true;
        searchStart = now;
      }
      // Keep pivoting in the last known turn direction while looking for the line.
      if (lastTurnDirection != 0 && now - searchStart < lineSearchMs) {
        driveMotors(lastTurnDirection, -lastTurnDirection); // Left and right motors will perform previous rotation to search for the line
      } else {
        driveMotors(0, 0); // Stop if the line was not reacquired before the timeout.
      }
    }
    }
  }

  if (hasRun && now - lastDisplayUpdate >= displayInterval) {
    lastDisplayUpdate = now;

    unsigned long leftCount = leftPulses;

    // Convert encoder pulses to estimated distance using wheel circumference.
    float circumferenceCm = 3.14159 * wheelDiameterCm;
    float leftCm = leftCount * circumferenceCm / leftPulsesPerWheelRevolution;
    float distanceCm = (leftCm);

    // First row: elapsed time, frozen when the finish marker is detected.
    lcd.setCursor(0, 0);
    unsigned long shownTime = isRunning ? elapsed : finishedElapsed;
    lcd.print("Time:");
    lcd.print(shownTime / 1000);
    lcd.print('.');
    lcd.print((shownTime % 1000) / 100);
    lcd.print("s    ");

    // Second row: live estimated distance.
    lcd.setCursor(0, 1);
    lcd.print("Dist: ");
    lcd.print(distanceCm, 1);
    lcd.print(" cm    ");
  }
}
