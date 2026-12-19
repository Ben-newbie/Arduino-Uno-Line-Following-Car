#include <LiquidCrystal.h>

/*
  Project Week 3 - Task I

  Sequence:
    1. Press SELECT once to start the automatic run.
    2. Follow the line until the left wheel encoder estimates 250 cm.
    3. Stop for two seconds while the LCD shows elapsed time and distance.
    4. Resume line following and keep showing elapsed time and distance.
    5. Stop when all three line sensors detect the black finish marker.

  Arduino Uno/Nano + LCD keypad shield + L298N + 3 line sensors + one encoder.
  LCD shield: RS=8, EN=9, D4=4, D5=5, D6=6, D7=7; keypad=A0
  L298N: IN1=A1, IN2=A2, IN3=A3, IN4=A4; fit ENA and ENB jumpers.
  Encoder: left encoder signal=D12, encoder ground=GND.
  Line sensors: left=D2, middle=D3, right=D11.

  Calibrate wheelDiameterCm and encoderPulsesPerRevolution for your robot.
  Check the three black-signal definitions against your sensor modules.
*/

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// LCD keypad shield and L298N motor-driver pins, matching the other sketches.
#define keypadPin A0
#define selectMin 600
#define selectMax 800
#define debounceMs 50

#define in1 A1
#define in2 A2
#define in3 A3
#define in4 A4

// Encoder and line-sensor pins.
#define encoderPin 12
#define leftLinePin 2
#define middleLinePin 3
#define rightLinePin 11

// Electrical level reported by each sensor over the black line.
#define leftBlackSignal LOW
#define middleBlackSignal HIGH
#define rightBlackSignal LOW

// Tune these values to the robot hardware and measured encoder output.
#define wheelDiameterCm 7.0
#define encoderPulsesPerRevolution 20.0
#define pauseDistanceCm 250.0
#define pauseDurationMs 2000UL
#define displayIntervalMs 250UL
// The ultrasonic sketch allows a longer pivot search for sharp turns.
// Give the robot time to swing around a tight corner and reacquire the line.
#define lineSearchMs 2500UL

enum RunState { WAITING, FOLLOWING_TO_PAUSE, PAUSING, FOLLOWING_TO_FINISH, FINISHED };
// The run state determines whether the car is starting, moving, paused, or done.
RunState state = WAITING;

unsigned long encoderPulses = 0;
bool previousEncoderState = HIGH;
unsigned long runStartedAt = 0;
unsigned long finishedAt = 0;
unsigned long pauseStartedAt = 0;
unsigned long lastDisplayAt = 0;
unsigned long lastSelectChangeAt = 0;
bool selectRaw = false;
bool selectStable = false;
int lastTurnDirection = 0;
bool searching = false;
unsigned long searchStartedAt = 0;
int previousLeftDirection = 0;
int previousRightDirection = 0;
bool finishMarkerCleared = false;

float travelledCm() {
  // Estimate distance from wheel rotations counted by the left encoder.
  const float wheelCircumferenceCm = 3.14159 * wheelDiameterCm;
  return encoderPulses * wheelCircumferenceCm / encoderPulsesPerRevolution;
}

void stopMotors() {
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
  previousLeftDirection = 0;
  previousRightDirection = 0;
}

// Directions: -1 reverse, 0 stop, 1 forward.
void driveMotors(int leftDirection, int rightDirection) {
  if (leftDirection == previousLeftDirection && rightDirection == previousRightDirection) return;

  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
  if (previousLeftDirection != 0 || previousRightDirection != 0) delay(5);
  digitalWrite(in1, rightDirection > 0 ? HIGH : LOW);
  digitalWrite(in2, rightDirection < 0 ? HIGH : LOW);
  digitalWrite(in3, leftDirection < 0 ? HIGH : LOW);
  digitalWrite(in4, leftDirection > 0 ? HIGH : LOW);
  previousLeftDirection = leftDirection;
  previousRightDirection = rightDirection;
}

void startRun(unsigned long now) {
  // Reset measurements and arm the first leg of the stop-and-resume sequence.
  encoderPulses = 0;
  previousEncoderState = digitalRead(encoderPin);
  runStartedAt = now;
  finishedAt = 0;
  pauseStartedAt = 0;
  lastDisplayAt = now - displayIntervalMs;
  lastTurnDirection = 0;
  searching = false;
  finishMarkerCleared = false;
  state = FOLLOWING_TO_PAUSE;
  lcd.clear();
}

void followLine(unsigned long now) {
  bool leftBlack = digitalRead(leftLinePin) == leftBlackSignal;
  bool middleBlack = digitalRead(middleLinePin) == middleBlackSignal;
  bool rightBlack = digitalRead(rightLinePin) == rightBlackSignal;

  // Three-sensor truth table: W=white, B=black.
  if (leftBlack && !middleBlack && !rightBlack) {          // B W W
    searching = false;
    lastTurnDirection = -1;
    driveMotors(-1, 1);
  } else if (leftBlack && middleBlack && !rightBlack) {    // B B W
    searching = false;
    lastTurnDirection = -1;
    driveMotors(-1, 1);
  } else if (!leftBlack && middleBlack && !rightBlack) {   // W B W
    searching = false;
    // Keep the most recent turn direction for a possible loss just after a bend.
    driveMotors(1, 1);
  } else if (!leftBlack && middleBlack && rightBlack) {    // W B B
    searching = false;
    lastTurnDirection = 1;
    driveMotors(1, -1);
  } else if (!leftBlack && !middleBlack && rightBlack) {   // W W B (right-side counterpart)
    searching = false;
    lastTurnDirection = 1;
    driveMotors(1, -1);
  } else if (leftBlack && !middleBlack && rightBlack) {    // B W B
    searching = false;
    driveMotors(0, 0);
  } else if (leftBlack && middleBlack && rightBlack) {     // B B B
    searching = false;
    driveMotors(0, 0);
  } else {
    // W W W: search briefly in the most recent turn direction, then stop.
    if (!searching) {
      searching = true;
      searchStartedAt = now;
    }
    if (lastTurnDirection != 0 && now - searchStartedAt < lineSearchMs) {
      driveMotors(lastTurnDirection, -lastTurnDirection);
    } else {
      driveMotors(0, 0);
    }
  }
}

void updateDisplay(unsigned long now) {
  if (now - lastDisplayAt < displayIntervalMs) return;
  lastDisplayAt = now;
  unsigned long elapsedMs = (state == FINISHED ? finishedAt : now) - runStartedAt;
  float cm = travelledCm();

  lcd.setCursor(0, 0);
  lcd.print(F("Time "));
  lcd.print(elapsedMs / 1000);
  lcd.print('.');
  lcd.print((elapsedMs % 1000) / 100);
  lcd.print(F(" s          "));

  lcd.setCursor(0, 1);
  lcd.print(F("Dist "));
  lcd.print(cm, 1);
  lcd.print(F(" cm         "));
}

void setup() {
  lcd.begin(16, 2);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);
  pinMode(encoderPin, INPUT_PULLUP);
  pinMode(leftLinePin, INPUT);
  pinMode(middleLinePin, INPUT);
  pinMode(rightLinePin, INPUT);
  pinMode(keypadPin, INPUT);
  stopMotors();

  lcd.print(F("Task I ready"));
  lcd.setCursor(0, 1);
  lcd.print(F("Press SELECT"));
}

void loop() {
  unsigned long now = millis();

  // Count encoder LOW-to-HIGH transitions, matching the existing project test.
  bool encoderState = digitalRead(encoderPin);
  if (encoderState == HIGH && previousEncoderState == LOW) encoderPulses++;
  previousEncoderState = encoderState;

  int keypadValue = analogRead(keypadPin);
  bool selectReading = keypadValue >= selectMin && keypadValue < selectMax;
  if (selectReading != selectRaw) {
    selectRaw = selectReading;
    lastSelectChangeAt = now;
  }
  if (now - lastSelectChangeAt >= debounceMs && selectReading != selectStable) {
    selectStable = selectReading;
    if (selectStable && (state == WAITING || state == FINISHED)) startRun(now);
  }

  if (state == FOLLOWING_TO_PAUSE) {
    if (travelledCm() >= pauseDistanceCm) {
      stopMotors();
      pauseStartedAt = now;
      state = PAUSING;
      lcd.clear();
    } else {
      followLine(now);
    }
  } else if (state == PAUSING) {
    stopMotors();
    if (now - pauseStartedAt >= pauseDurationMs) {
      state = FOLLOWING_TO_FINISH;
      // Keep the last turn direction so an immediate line loss can use the
      // same 1.5-second pivot search as line follower.
      searching = false;
    }
  } else if (state == FOLLOWING_TO_FINISH) {
    bool leftBlack = digitalRead(leftLinePin) == leftBlackSignal;
    bool middleBlack = digitalRead(middleLinePin) == middleBlackSignal;
    bool rightBlack = digitalRead(rightLinePin) == rightBlackSignal;
    bool finishMarker = leftBlack && middleBlack && rightBlack;
    // The robot may still be over the 250 cm marker when the pause ends.
    // Drive forward across that marker, then accept a later all-black marker.
    if (!finishMarker) finishMarkerCleared = true;
    if (finishMarker && finishMarkerCleared) {
      stopMotors();
      finishedAt = now;
      state = FINISHED;
    } else if (finishMarker) {
      driveMotors(1, 1);
    } else {
      followLine(now);
    }
  } else {
    stopMotors();
  }

  if (state == FOLLOWING_TO_PAUSE || state == PAUSING ||
      state == FOLLOWING_TO_FINISH || state == FINISHED) {
    updateDisplay(now);
  }
}
