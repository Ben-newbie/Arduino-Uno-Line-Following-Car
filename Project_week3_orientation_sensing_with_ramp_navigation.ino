#include <LiquidCrystal.h>
#include <math.h>
#include <avr/interrupt.h>

/*
  Task 2 orientation sketch: detect a ramp, stop at its crest, then turn.
  The MPU-6050 accelerometer estimates tilt and the gyroscope tracks turning
  and helps correct heading. SELECT starts after calibration on a level floor.
*/

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

#define KEYPAD_PIN A0
#define IN1 A1
#define IN2 A2
#define IN3 A3
#define IN4 A4

#define MPU_SDA_PIN 12
#define MPU_SCL_PIN A5
#define I2C_HALF_PERIOD_US 5
#define I2C_CLOCK_TIMEOUT_US 2000UL

#define RAMP_ENTER_DEG 6.0f
#define FLAT_PITCH_DEG 5.0f
#define RAMP_CONFIRM_MS 80UL
#define CREST_SETTLE_MS 4000UL
#define TURN_SETTLE_MS 150UL
#define CLIMB_TIMEOUT_MS 20000UL
#define TURN_TIMEOUT_MS 8000UL
#define TURN_TARGET_DEG 360.0f
// The last run settled at 370 degrees; command the stop 10 degrees earlier.
#define TURN_BRAKE_LEAD_DEG 10.0f

#define SAMPLE_INTERVAL_US 10000UL
#define MAX_SAMPLE_GAP_US 100000UL
#define DISPLAY_INTERVAL_MS 100UL
#define GYRO_LSB_PER_DEG_PER_SEC 32.8f  // MPU-6050 at +/-1000 deg/s.
#define DEGREES_PER_RADIAN 57.2957795f
#define TILT_FILTER_TAU_SECONDS 0.35f

enum Phase { Ready, Driving, OnRamp, CrestStop, Turning, TurnSettling, Finished, Fault };
// Main sequence: wait, drive toward ramp, climb, pause at the crest, turn, finish.
Phase phase = Ready;
unsigned long phaseStartedAt = 0;
unsigned long driveStartedAt = 0;
unsigned long conditionSince = 0;
unsigned long lastSampleUs = 0;
unsigned long lastDisplayAt = 0;

byte mpuAddress = 0x68;
struct Vector3 {
  float x;
  float y;
  float z;
};

struct Motion {
  Vector3 acceleration;
  Vector3 gyroRate;
};

Vector3 levelGravity = {0.0f, 0.0f, 1.0f};
Vector3 estimatedGravity = {0.0f, 0.0f, 1.0f};
Vector3 gyroBias = {0.0f, 0.0f, 0.0f};
float tiltDeg = 0.0f;
float peakRampDeg = 0.0f;
float turnDegrees = 0.0f;
float previousYawRate = 0.0f;

bool readMotion(Motion &motion);
void correctForwardHeading(const Motion &motion, float dt);
float vectorLength(const Vector3 &vector);
void updateTilt(const Motion &motion, float dt);

// Starting right-wheel power when driving forward. The gyro trims it while driving.
#define RIGHT_FORWARD_POWER_PERCENT 80
#define RIGHT_TURN_POWER_PERCENT 85
#define MIN_FORWARD_POWER_PERCENT 50
#define MAX_FORWARD_POWER_PERCENT 98
static_assert(RIGHT_FORWARD_POWER_PERCENT >= MIN_FORWARD_POWER_PERCENT &&
              RIGHT_FORWARD_POWER_PERCENT <= MAX_FORWARD_POWER_PERCENT,
              "Forward power is outside the steering range");
static_assert(RIGHT_TURN_POWER_PERCENT >= 1 && RIGHT_TURN_POWER_PERCENT <= 100,
              "Turn power must be 1 to 100 percent");
float forwardHeadingErrorDeg = 0.0f;
#define RIGHT_MOTOR_PORT_MASK (_BV(PC1) | _BV(PC2))  // Uno A1 and A2.
#define RIGHT_PWM_INTERRUPTS (_BV(OCIE2A) | _BV(OCIE2B))
#define RIGHT_PWM_PERIOD_TICKS (F_CPU / 64UL / 1000UL)
volatile byte rightMotorDriveBits = 0;

ISR(TIMER2_COMPA_vect) {
  // Start each PWM period by applying the selected right-motor direction.
  PORTC = (PORTC & ~RIGHT_MOTOR_PORT_MASK) | rightMotorDriveBits;
}

ISR(TIMER2_COMPB_vect) {
  // End the PWM pulse to control average motor power.
  PORTC &= ~RIGHT_MOTOR_PORT_MASK;
}

void setRightPwmPercent(byte percent) {
  OCR2B = RIGHT_PWM_PERIOD_TICKS * percent / 100 - 1;
}

void correctForwardHeading(const Motion &motion, float dt) {
  // Project the gyro onto the chassis-up axis measured on the starting floor.
  // Positive yaw is a left turn, so reduce right-wheel power to steer back.
  const float yawRate = (motion.gyroRate.x - gyroBias.x) * levelGravity.x
                      + (motion.gyroRate.y - gyroBias.y) * levelGravity.y
                      + (motion.gyroRate.z - gyroBias.z) * levelGravity.z;
  forwardHeadingErrorDeg += yawRate * dt;
  const float power = RIGHT_FORWARD_POWER_PERCENT - 1.5f * forwardHeadingErrorDeg
                                               - 0.2f * yawRate;
  const float bounded = fminf(MAX_FORWARD_POWER_PERCENT, fmaxf(MIN_FORWARD_POWER_PERCENT, power));
  setRightPwmPercent((byte)(bounded + 0.5f));
}

void configureRightMotorPwm() {
  TCCR2B = 0;
  TIMSK2 &= ~RIGHT_PWM_INTERRUPTS;
  TCCR2A = _BV(WGM21);
  OCR2A = RIGHT_PWM_PERIOD_TICKS - 1;
  setRightPwmPercent(RIGHT_FORWARD_POWER_PERCENT);
  TCCR2B = _BV(CS22);  // Prescaler 64, approximately 1 kHz.
}

// The left motor stays at full power. The right direction inputs are pulsed
// while moving, so the L298N wiring and ENA/ENB jumpers stay in place.
void driveMotors(int left, int right) {
  static int previousLeft = 0;
  static int previousRight = 0;

  if (left == previousLeft && right == previousRight) return;

  TIMSK2 &= ~RIGHT_PWM_INTERRUPTS;
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  if (previousLeft != 0 || previousRight != 0) delay(5);

  digitalWrite(IN1, right > 0 ? HIGH : LOW);
  digitalWrite(IN2, right < 0 ? HIGH : LOW);
  digitalWrite(IN3, left < 0 ? HIGH : LOW);
  digitalWrite(IN4, left > 0 ? HIGH : LOW);

  const byte power = right > 0 ? RIGHT_FORWARD_POWER_PERCENT : RIGHT_TURN_POWER_PERCENT;
  if (right != 0 && power < 100) {
    setRightPwmPercent(power);
    rightMotorDriveBits = right > 0 ? _BV(PC1) : _BV(PC2);
    TCNT2 = 0;
    TIFR2 = _BV(OCF2A) | _BV(OCF2B);
    TIMSK2 |= RIGHT_PWM_INTERRUPTS;
  }
  previousLeft = left;
  previousRight = right;
}

void clearRow(byte row) {
  lcd.setCursor(0, row);
  lcd.print(F("                "));
  lcd.setCursor(0, row);
}

void failAndStop(const __FlashStringHelper *message) {
  driveMotors(0, 0);
  phase = Fault;
  clearRow(0);
  lcd.print(F("Stopped"));
  clearRow(1);
  lcd.print(message);
}

// Software I2C uses open-drain signals. The bus needs external pull-ups
// at the voltage supported by the MPU-6050 breakout.
void i2cRelease(byte pin) {
  pinMode(pin, INPUT);
}

void i2cPullLow(byte pin) {
  pinMode(pin, OUTPUT);
}

bool i2cRaiseClock() {
  i2cRelease(MPU_SCL_PIN);
  const unsigned long startedAt = micros();

  while (digitalRead(MPU_SCL_PIN) == LOW) {
    if (micros() - startedAt >= I2C_CLOCK_TIMEOUT_US) return false;
  }

  delayMicroseconds(I2C_HALF_PERIOD_US);
  return true;
}

bool i2cStart() {
  i2cRelease(MPU_SDA_PIN);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  if (!i2cRaiseClock() || digitalRead(MPU_SDA_PIN) == LOW) return false;

  i2cPullLow(MPU_SDA_PIN);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  i2cPullLow(MPU_SCL_PIN);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  return true;
}

bool i2cStop() {
  i2cPullLow(MPU_SCL_PIN);
  i2cPullLow(MPU_SDA_PIN);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  const bool clockReleased = i2cRaiseClock();
  i2cRelease(MPU_SDA_PIN);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  return clockReleased && digitalRead(MPU_SDA_PIN) == HIGH;
}

bool i2cWriteBit(bool high) {
  if (high) {
    i2cRelease(MPU_SDA_PIN);
  } else {
    i2cPullLow(MPU_SDA_PIN);
  }

  delayMicroseconds(I2C_HALF_PERIOD_US);
  if (!i2cRaiseClock()) return false;
  i2cPullLow(MPU_SCL_PIN);
  return true;
}

bool i2cReadBit(bool &high) {
  i2cRelease(MPU_SDA_PIN);
  delayMicroseconds(I2C_HALF_PERIOD_US);
  if (!i2cRaiseClock()) return false;
  high = digitalRead(MPU_SDA_PIN) == HIGH;
  i2cPullLow(MPU_SCL_PIN);
  return true;
}

bool i2cWriteByte(byte value) {
  for (byte mask = 0x80; mask != 0; mask >>= 1) {
    if (!i2cWriteBit((value & mask) != 0)) return false;
  }

  bool nack;
  return i2cReadBit(nack) && !nack;
}

bool i2cReadByte(byte &value, bool acknowledge) {
  value = 0;
  for (byte bit = 0; bit < 8; bit++) {
    bool high;
    if (!i2cReadBit(high)) return false;
    value = (value << 1) | high;
  }

  return i2cWriteBit(!acknowledge);
}

bool readRegisters(byte reg, byte *data, byte count) {
  // Write the register address, then read the requested bytes in one I2C transaction.
  const byte writeAddress = mpuAddress << 1;
  bool ok = i2cStart() && i2cWriteByte(writeAddress) && i2cWriteByte(reg)
         && i2cStart() && i2cWriteByte(writeAddress | 1);

  for (byte i = 0; ok && i < count; i++) {
    ok = i2cReadByte(data[i], i + 1 < count);
  }

  return i2cStop() && ok;
}

bool writeRegister(byte reg, byte data) {
  const bool ok = i2cStart() && i2cWriteByte(mpuAddress << 1)
               && i2cWriteByte(reg) && i2cWriteByte(data);
  return i2cStop() && ok;
}

bool configureMpu() {
  byte who = 0;
  if (!readRegisters(0x75, &who, 1) || who != 0x68) {
    mpuAddress = 0x69;
    if (!readRegisters(0x75, &who, 1) || who != 0x68) return false;
  }

  if (!writeRegister(0x6B, 0x01)) return false;  // Wake and use gyro clock.
  delay(100);
  return writeRegister(0x1A, 0x03) &&  // Digital low-pass filter.
         writeRegister(0x19, 0x09) &&  // 100 Hz output.
         writeRegister(0x1B, 0x10) &&  // Gyro +/-1000 deg/s.
         writeRegister(0x1C, 0x00);    // Accelerometer +/-2 g.
}

int16_t signedWord(byte highByte, byte lowByte) {
  return (int16_t)(((uint16_t)highByte << 8) | lowByte);
}

bool readMotion(Motion &motion) {
  // Read accelerometer and gyroscope values together from the MPU-6050.
  byte data[14];
  if (!readRegisters(0x3B, data, sizeof(data))) return false;

  const float accelLsbPerG = 16384.0f;  // MPU-6050 at +/-2 g.
  motion.acceleration.x = signedWord(data[0], data[1]) / accelLsbPerG;
  motion.acceleration.y = signedWord(data[2], data[3]) / accelLsbPerG;
  motion.acceleration.z = signedWord(data[4], data[5]) / accelLsbPerG;
  motion.gyroRate.x = signedWord(data[8], data[9]) / GYRO_LSB_PER_DEG_PER_SEC;
  motion.gyroRate.y = signedWord(data[10], data[11]) / GYRO_LSB_PER_DEG_PER_SEC;
  motion.gyroRate.z = signedWord(data[12], data[13]) / GYRO_LSB_PER_DEG_PER_SEC;
  return true;
}

float vectorLength(const Vector3 &vector) {
  return sqrtf(vector.x * vector.x + vector.y * vector.y + vector.z * vector.z);
}

bool calibrateOnLevelFloor() {
  // Average still readings to learn the floor direction and gyro's zero-rate bias.
  const unsigned int samples = 120;
  Vector3 gravitySum = {0.0f, 0.0f, 0.0f};
  Vector3 gyroSum = {0.0f, 0.0f, 0.0f};

  for (unsigned int i = 0; i < samples; i++) {
    Motion motion;
    if (!readMotion(motion)) return false;
    gravitySum.x += motion.acceleration.x;
    gravitySum.y += motion.acceleration.y;
    gravitySum.z += motion.acceleration.z;
    gyroSum.x += motion.gyroRate.x;
    gyroSum.y += motion.gyroRate.y;
    gyroSum.z += motion.gyroRate.z;
    delay(10);
  }

  const float gravityLength = vectorLength(gravitySum);
  if (gravityLength < 0.8f * samples || gravityLength > 1.2f * samples) return false;

  levelGravity = {gravitySum.x / gravityLength,
                  gravitySum.y / gravityLength,
                  gravitySum.z / gravityLength};
  estimatedGravity = levelGravity;
  gyroBias = {gyroSum.x / samples, gyroSum.y / samples, gyroSum.z / samples};
  tiltDeg = 0.0f;
  return true;
}

void updateTilt(const Motion &motion, float dt) {
  // Gyroscope data predicts short-term tilt; accelerometer data slowly corrects drift.
  const float rotationX = (motion.gyroRate.x - gyroBias.x) * dt / DEGREES_PER_RADIAN;
  const float rotationY = (motion.gyroRate.y - gyroBias.y) * dt / DEGREES_PER_RADIAN;
  const float rotationZ = (motion.gyroRate.z - gyroBias.z) * dt / DEGREES_PER_RADIAN;

  // Predict the gravity direction in the sensor frame using the gyro.
  Vector3 gravity = {
    estimatedGravity.x + rotationZ * estimatedGravity.y - rotationY * estimatedGravity.z,
    estimatedGravity.y + rotationX * estimatedGravity.z - rotationZ * estimatedGravity.x,
    estimatedGravity.z + rotationY * estimatedGravity.x - rotationX * estimatedGravity.y
  };

  // Use accelerometer correction when the measured magnitude is near 1 g.
  const float accelerationLength = vectorLength(motion.acceleration);
  if (accelerationLength >= 0.8f && accelerationLength <= 1.2f) {
    const float gyroWeight = TILT_FILTER_TAU_SECONDS / (TILT_FILTER_TAU_SECONDS + dt);
    const float accelWeight = (1.0f - gyroWeight) / accelerationLength;
    gravity.x = gyroWeight * gravity.x + accelWeight * motion.acceleration.x;
    gravity.y = gyroWeight * gravity.y + accelWeight * motion.acceleration.y;
    gravity.z = gyroWeight * gravity.z + accelWeight * motion.acceleration.z;
  }

  const float gravityLength = vectorLength(gravity);
  estimatedGravity = {gravity.x / gravityLength,
                      gravity.y / gravityLength,
                      gravity.z / gravityLength};

  const float alignment = estimatedGravity.x * levelGravity.x +
                          estimatedGravity.y * levelGravity.y +
                          estimatedGravity.z * levelGravity.z;
  tiltDeg = acosf(fminf(1.0f, fmaxf(-1.0f, alignment))) * DEGREES_PER_RADIAN;
}

void enterPhase(Phase next) {
  // Reset phase timing and condition tracking whenever the task changes stages.
  phase = next;
  phaseStartedAt = millis();
  conditionSince = 0;
  lastDisplayAt = phaseStartedAt - DISPLAY_INTERVAL_MS;
}

bool heldLongEnough(bool condition, unsigned long now, unsigned long duration) {
  // Require a condition to remain true for the full duration to reject brief spikes.
  if (!condition) {
    conditionSince = 0;
    return false;
  }

  if (conditionSince == 0) conditionSince = now;
  return now - conditionSince >= duration;
}

void showMotion() {
  clearRow(0);
  const bool showLiveAngle = phase == Driving || phase == OnRamp;
  lcd.print(showLiveAngle ? F("Ramp: ") : F("Peak: "));
  lcd.print(showLiveAngle ? tiltDeg : peakRampDeg, 1);
  lcd.print(F(" deg"));

  clearRow(1);
  switch (phase) {
    case Driving: lcd.print(F("Approaching ramp")); break;
    case OnRamp: lcd.print(F("Climbing")); break;
    case CrestStop: lcd.print(F("Top: stopped")); break;
    case Turning:
    case TurnSettling:
    case Finished:
      lcd.print(phase == Finished ? F("Done ") : F("Turn "));
      lcd.print(fabsf(turnDegrees), 0);
      lcd.print(F(" deg"));
      break;
    default: break;
  }

  lastDisplayAt = millis();
}

void setup() {
  const byte motorPins[] = {IN1, IN2, IN3, IN4};
  for (byte pin : motorPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }

  configureRightMotorPwm();
  lcd.begin(16, 2);
  // Write the output latch LOW before switching these pins to open drain.
  digitalWrite(MPU_SDA_PIN, LOW);
  digitalWrite(MPU_SCL_PIN, LOW);
  i2cRelease(MPU_SDA_PIN);
  i2cRelease(MPU_SCL_PIN);

  if (!configureMpu()) {
    failAndStop(F("MPU not found"));
    return;
  }

  lcd.print(F("Press SELECT"));
  lcd.setCursor(0, 1);
  lcd.print(F("On level floor"));
}

void loop() {
  if (phase == Finished || phase == Fault) return;

  if (phase == Ready) {
    // SELECT begins calibration; the robot must be still and level at this point.
    const int reading = analogRead(KEYPAD_PIN);
    if (!heldLongEnough(reading >= 600 && reading < 800, millis(), 50)) return;

    clearRow(0);
    lcd.print(F("Calibrating"));
    clearRow(1);
    lcd.print(F("Keep car still"));

    if (!calibrateOnLevelFloor()) {
      failAndStop(F("MPU read error"));
      return;
    }

    forwardHeadingErrorDeg = 0.0f;
    driveMotors(1, 1);
    enterPhase(Driving);
    driveStartedAt = phaseStartedAt;
    lastSampleUs = micros();
    return;
  }

  const unsigned long sampleUs = micros();
  const unsigned long elapsedUs = sampleUs - lastSampleUs;
  if (elapsedUs < SAMPLE_INTERVAL_US) return;
  if (elapsedUs > MAX_SAMPLE_GAP_US) {
    failAndStop(F("Sample timeout"));
    return;
  }

  Motion motion;
  if (!readMotion(motion)) {
    failAndStop(F("MPU read error"));
    return;
  }
  lastSampleUs = sampleUs;

  const unsigned long now = millis();
  const float dt = elapsedUs / 1000000.0f;
  updateTilt(motion, dt);

  if (phase == Driving || phase == OnRamp) {
    if (now - driveStartedAt >= CLIMB_TIMEOUT_MS) {
      failAndStop(phase == Driving ? F("Ramp not seen") : F("Top not seen"));
      return;
    }
    correctForwardHeading(motion, dt);
  }

  switch (phase) {
    case Driving:
      // Enter ramp mode only after tilt stays above the threshold long enough.
      if (heldLongEnough(tiltDeg >= RAMP_ENTER_DEG, now, RAMP_CONFIRM_MS)) {
        peakRampDeg = tiltDeg;
        enterPhase(OnRamp);
      }
      break;

    case OnRamp:
      // Track the steepest angle; reaching nearly level again marks the crest.
      peakRampDeg = fmaxf(peakRampDeg, tiltDeg);
      if (tiltDeg <= FLAT_PITCH_DEG) {
        driveMotors(0, 0);
        enterPhase(CrestStop);
      }
      break;

    case CrestStop:
      if (now - phaseStartedAt >= CREST_SETTLE_MS) {
        turnDegrees = 0.0f;
        previousYawRate = 0.0f;
        // Turn clockwise with the left wheels forward and right wheels reversed.
        driveMotors(1, -1);
        enterPhase(Turning);
        lastSampleUs = micros();
      }
      break;

    case Turning:
    case TurnSettling: {
      // Integrate yaw rate over time to estimate the amount of rotation so far.
      const float yawRate = motion.gyroRate.z - gyroBias.z;
      turnDegrees += 0.5f * (previousYawRate + yawRate) * dt;
      previousYawRate = yawRate;

      if (phase == Turning) {
        if (fabsf(turnDegrees) >= TURN_TARGET_DEG - TURN_BRAKE_LEAD_DEG) {
          driveMotors(0, 0);
          enterPhase(TurnSettling);
        } else if (now - phaseStartedAt >= TURN_TIMEOUT_MS) {
          failAndStop(F("Turn timeout"));
          return;
        }
      } else if (now - phaseStartedAt >= TURN_SETTLE_MS) {
        enterPhase(Finished);
      }
      break;
    }

    default: break;
  }

  if (millis() - lastDisplayAt >= DISPLAY_INTERVAL_MS) showMotion();
}
