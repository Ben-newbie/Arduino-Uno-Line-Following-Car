#include <LiquidCrystal.h>
#include <SoftwareSerial.h>

// HC-05 manual control: F = forward, B = backward, L = left, R = right, S = stop.
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
SoftwareSerial Bluetooth(13, A5); // Arduino RX, TX

#define IN1 A1
#define IN2 A2
#define IN3 A3
#define IN4 A4

// With both L298N enable jumpers fitted, the direction pins control the motors.
void driveMotors(int leftDirection, int rightDirection) {
  static int previousLeft = 0;
  static int previousRight = 0;
  if (leftDirection == previousLeft && rightDirection == previousRight) return;

  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);
  if (previousLeft != 0 || previousRight != 0) delay(5);

  digitalWrite(IN1, rightDirection > 0 ? HIGH : LOW);
  digitalWrite(IN2, rightDirection < 0 ? HIGH : LOW);
  digitalWrite(IN3, leftDirection < 0 ? HIGH : LOW);
  digitalWrite(IN4, leftDirection > 0 ? HIGH : LOW);

  previousLeft = leftDirection;
  previousRight = rightDirection;
}

void handleBluetoothCommand(char command) {
  if (command >= 'a' && command <= 'z') command -= ('a' - 'A');
  if (command == '\r' || command == '\n' || command == ' ') return;

  switch (command) {
    case 'F':
      driveMotors(1, 1);
      lcd.clear();
      lcd.print("Forward");
      Bluetooth.println("FORWARD");
      break;
    case 'B':
      driveMotors(-1, -1);
      lcd.clear();
      lcd.print("Backward");
      Bluetooth.println("BACKWARD");
      break;
    case 'L':
      driveMotors(-1, 1);
      lcd.clear();
      lcd.print("Left");
      Bluetooth.println("LEFT");
      break;
    case 'R':
      driveMotors(1, -1);
      lcd.clear();
      lcd.print("Right");
      Bluetooth.println("RIGHT");
      break;
    case 'S':
      driveMotors(0, 0);
      lcd.clear();
      lcd.print("Stopped");
      Bluetooth.println("STOP");
      break;
    default:
      Bluetooth.println("Use F/B/L/R/S");
      break;
  }
}

void setup() {
  lcd.begin(16, 2);
  Bluetooth.begin(9600);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  driveMotors(0, 0);

  lcd.print("Bluetooth ready");
  lcd.setCursor(0, 1);
  lcd.print("F/B/L/R/S");
}

void loop() {
  while (Bluetooth.available()) {
    handleBluetoothCommand((char)Bluetooth.read());
  }
}
