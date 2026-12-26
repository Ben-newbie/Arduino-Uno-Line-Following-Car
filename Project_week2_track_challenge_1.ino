#include <LiquidCrystal.h>

/*
  Automatic line-following sketch without Bluetooth.
  SELECT starts a run; three sensors steer the motors and an encoder estimates
  distance. The LCD updates elapsed time and estimated distance once per second.
*/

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

#define leftBlackSignal LOW   // Black LOW, white HIGH.
#define middleBlackSignal HIGH // Black HIGH, white LOW; verify with track surfaces.
#define rightBlackSignal LOW  // Veroboard sensor: black LOW, white HIGH.

// Measure these on your robot and replace the example values.
const float wheelDiameterCm = 7;
const float leftPulsesPerWheelRevolution = 20.0;
// Match Task_I_250cm_Stop_Resume: allow a longer pivot to recover sharp turns.
const unsigned long lineSearchMs = 2000;
int lastTurnDirection = 0; // -1 left, 1 right, 0 no known direction.
bool searching = false;
unsigned long searchStart = 0;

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
  // Reset the run measurements and line-search state before moving again.
  leftPulses = 0;
  startTime = now;
  finishedElapsed = 0;
  lastTurnDirection = 0;
  searching = false;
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
    // Convert each sensor's electrical signal into a black/white decision.
    bool leftBlack = digitalRead(leftLineSensor) == leftBlackSignal;
    bool middleBlack = digitalRead(middleLineSensor) == middleBlackSignal;
    bool rightBlack = digitalRead(rightLineSensor) == rightBlackSignal;
    if (leftBlack && rightBlack) {
      // Both outer sensors see black (BWB or BBB): stop. BBB is the finish marker.
      searching = false;
      driveMotors(0, 0);
      if (middleBlack) {
        finishedElapsed = now - startTime;
        isRunning = false;
        lastDisplayUpdate = now - displayInterval; // Show the final time now.
      }
    } else if (leftBlack && middleBlack) { // BBW: pivot left
      searching = false;
      lastTurnDirection = -1;
      driveMotors(-1, 1);
    } else if (leftBlack) { // BWW: pivot left
      searching = false;
      lastTurnDirection = -1;
      driveMotors(-1, 1);
    } else if (rightBlack && middleBlack) { // WBB: pivot right
      searching = false;
      lastTurnDirection = 1;
      driveMotors(1, -1);
    } else if (rightBlack) { // WWB: pivot right
      searching = false;
      lastTurnDirection = 1;
      driveMotors(1, -1);
    } else if (middleBlack) { // WBW: move forward
      searching = false;
      driveMotors(1, 1);
    } else {
      // All white: search briefly in the last known turn direction.
      if (!searching) {
        searching = true;
        searchStart = now;
      }
      // Pivot in the most recent direction for up to 2.5 seconds, then stop.
      if (lastTurnDirection != 0 && now - searchStart < lineSearchMs) {
        driveMotors(lastTurnDirection, -lastTurnDirection);
      } else {
        driveMotors(0, 0);
      }
    }
  }

  if (hasRun && now - lastDisplayUpdate >= displayInterval) {
    lastDisplayUpdate = now;

    unsigned long leftCount = leftPulses;

    // One encoder pulse represents this fraction of a wheel revolution.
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
