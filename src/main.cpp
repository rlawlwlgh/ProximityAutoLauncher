#include <Arduino.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>

constexpr uint8_t SERVO9_PIN = 9;
constexpr uint8_t SERVO10_PIN = 10;
constexpr uint8_t POT_PIN = A2;

constexpr int SERVO9_HOME = 0;
constexpr int SERVO10_HOME = 90;
constexpr unsigned long SERVO10_STEP_MS = 20;
constexpr int SERVO10_STEP_DEG = 6;

// HC-SR04
constexpr uint8_t TRIG_PIN = A0;
constexpr uint8_t ECHO_PIN = 12;
constexpr unsigned long ECHO_TIMEOUT_US = 25000;

// NeoPixel
constexpr uint8_t PIXEL_PIN = 11;
constexpr uint8_t PIXEL_COUNT = 16;
constexpr uint8_t PIXEL_BRIGHTNESS = 32;

// TB6612FNG
constexpr uint8_t PWMA_PIN = 3;
constexpr uint8_t AIN2_PIN = 4;
constexpr uint8_t AIN1_PIN = 5;
constexpr uint8_t STBY_PIN = 6;
constexpr uint8_t MOTOR_PWM = 120;
constexpr unsigned long MOTOR_PAUSE_MS = 100;

// 가변저항 및 거리 기록
constexpr int POT_LOW = 170;
constexpr int POT_HIGH = 853;
constexpr int BIN_COUNT = 9;
constexpr int BIN_WIDTH_DEG = 20;
constexpr int NO_BIN = -1;
constexpr float NO_DISTANCE = -1.0f;
constexpr int NO_REPRESENTATIVE = -1;

// 거리 기준의 단위: 0.1cm
constexpr int RED_LIMIT_TENTHS = 200;
constexpr int YELLOW_LIMIT_TENTHS = 300;

constexpr unsigned long POT_SAMPLE_MS = 10;
constexpr unsigned long TELEMETRY_MS = 100;

Servo servo9;
Servo servo10;
Adafruit_NeoPixel pixels(PIXEL_COUNT, PIXEL_PIN, NEO_GRBW + NEO_KHZ800);

enum class MotorDirection { motorForward, motorBackward };

MotorDirection motorDirection = MotorDirection::motorForward;
MotorDirection requestedMotorDirection = MotorDirection::motorForward;

bool motorReversing = false;
unsigned long motorPausedAt = 0;
unsigned long lastPotSampleAt = 0;
unsigned long lastTelemetryAt = 0;

// 단위: 0.1cm. 예: 185는 18.5cm
int representativeTenths[BIN_COUNT];
float visitMinCm = NO_DISTANCE;
int activeBin = NO_BIN;
bool pixelsDirty = false;

int servo10TargetBin = NO_BIN;
int servo10TargetAngle = SERVO10_HOME;
int servo10CommandAngle = SERVO10_HOME;
unsigned long lastServo10StepAt = 0;

uint32_t distanceColor(int tenths) {
  if (tenths == NO_REPRESENTATIVE)
    return pixels.Color(0, 0, 0, 0);
  if (tenths > YELLOW_LIMIT_TENTHS)
    return pixels.Color(0, 255, 0, 0);
  if (tenths > RED_LIMIT_TENTHS)
    return pixels.Color(255, 255, 0, 0);
  return pixels.Color(255, 0, 0, 0);
}

int angleBin(int adc) {
  if (adc < POT_LOW || adc > POT_HIGH)
    return NO_BIN;

  // ADC 853 → 0°, ADC 170 → 180°
  const int bin = (POT_HIGH - adc) * BIN_COUNT / (POT_HIGH - POT_LOW);
  return (bin < BIN_COUNT) ? bin : BIN_COUNT - 1;
}

void updateServo10Target() {
  int bestBin = NO_BIN;
  int bestDistance = RED_LIMIT_TENTHS + 1;

  for (int i = 0; i < BIN_COUNT; ++i) {
    const int distance = representativeTenths[i];

    if (distance == NO_REPRESENTATIVE || distance > RED_LIMIT_TENTHS) {
      continue;
    }

    // 최솟값이 같으면 현재 목표 구간을 유지
    if (distance < bestDistance || (distance == bestDistance && i == servo10TargetBin)) {
      bestBin = i;
      bestDistance = distance;
    }
  }

  if (bestBin == NO_BIN || bestBin == servo10TargetBin)
    return;

  const int centerAngle = bestBin * BIN_WIDTH_DEG + BIN_WIDTH_DEG / 2;
  servo10TargetAngle = 180 - centerAngle;
  servo10TargetBin = bestBin;
}

void moveServo10(unsigned long now) {
  if (servo10CommandAngle == servo10TargetAngle)
    return;
  if (now - lastServo10StepAt < SERVO10_STEP_MS)
    return;

  lastServo10StepAt = now;

  const int remaining = servo10TargetAngle - servo10CommandAngle;
  const int step = constrain(remaining, -SERVO10_STEP_DEG, SERVO10_STEP_DEG);

  servo10CommandAngle += step;
  servo10.write(servo10CommandAngle);
}

void updateActiveBin(int adc) {
  const int nextBin = angleBin(adc);
  if (nextBin == activeBin)
    return;

  // 구간을 벗어날 때 해당 구간의 거리 최솟값을 확정
  if (activeBin != NO_BIN && visitMinCm != NO_DISTANCE) {
    const int newTenths = static_cast<int>(visitMinCm * 10.0f + 0.5f);
    const uint32_t newColor = distanceColor(newTenths);

    if (newColor != distanceColor(representativeTenths[activeBin])) {
      // 구간 0~8 → LED 8~0
      const int ledIndex = BIN_COUNT - 1 - activeBin;
      pixels.setPixelColor(ledIndex, newColor);
      pixelsDirty = true;
    }

    representativeTenths[activeBin] = newTenths;
    updateServo10Target();
  }

  activeBin = nextBin;
  visitMinCm = NO_DISTANCE;
}

void driveMotor() {
  switch (motorDirection) {
  case MotorDirection::motorForward:
    digitalWrite(AIN1_PIN, HIGH);
    digitalWrite(AIN2_PIN, LOW);
    break;

  case MotorDirection::motorBackward:
    digitalWrite(AIN1_PIN, LOW);
    digitalWrite(AIN2_PIN, HIGH);
    break;
  }

  analogWrite(PWMA_PIN, MOTOR_PWM);
}

void updateMotor(unsigned long now) {
  if (now - lastPotSampleAt >= POT_SAMPLE_MS) {
    lastPotSampleAt = now;
    const int potValue = analogRead(POT_PIN);
    updateActiveBin(potValue);

    if (potValue < POT_LOW) {
      requestedMotorDirection = MotorDirection::motorBackward;
    } else if (potValue > POT_HIGH) {
      requestedMotorDirection = MotorDirection::motorForward;
    }
    // 170~853에서는 새 방향을 지정하지 않음
  }

  if (motorReversing) {
    if (now - motorPausedAt >= MOTOR_PAUSE_MS) {
      motorDirection = requestedMotorDirection;
      driveMotor();
      motorReversing = false;
    }
    return;
  }

  if (requestedMotorDirection != motorDirection) {
    analogWrite(PWMA_PIN, 0);
    motorPausedAt = now;
    motorReversing = true;
  }
}

void printTelemetry(unsigned long now) {
  if (now - lastTelemetryAt < TELEMETRY_MS)
    return;
  lastTelemetryAt = now;

  const int adcAtTrigger = analogRead(POT_PIN);
  updateActiveBin(adcAtTrigger);

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  const unsigned long echoUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

  Serial.print(F("A2 ADC: "));
  Serial.print(adcAtTrigger);
  Serial.print(F(" | Distance: "));

  if (echoUs == 0) {
    Serial.print(F("timeout"));
  } else {
    const float distanceCm = echoUs * 0.0343f / 2.0f;
    Serial.print(distanceCm, 1);
    Serial.print(F(" cm"));

    if (activeBin != NO_BIN && distanceCm >= 2.0f && distanceCm <= 400.0f &&
        (visitMinCm == NO_DISTANCE || distanceCm < visitMinCm)) {
      visitMinCm = distanceCm;
    }
  }

  Serial.print(F(" | MIN20 (cm): ["));
  for (int i = 0; i < BIN_COUNT; ++i) {
    if (i > 0)
      Serial.print(',');

    const int tenths = representativeTenths[i];
    if (tenths == NO_REPRESENTATIVE) {
      Serial.print('-');
    } else {
      Serial.print(tenths / 10);
      Serial.print('.');
      Serial.print(tenths % 10);
    }
  }
  Serial.println(']');
}

void setup() {
  Serial.begin(9600);

  for (int i = 0; i < BIN_COUNT; ++i) {
    representativeTenths[i] = NO_REPRESENTATIVE;
  }

  pixels.begin();
  pixels.setBrightness(PIXEL_BRIGHTNESS);
  pixels.clear();
  pixels.show();

  pinMode(POT_PIN, INPUT);

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  pinMode(STBY_PIN, OUTPUT);
  digitalWrite(STBY_PIN, LOW);
  pinMode(PWMA_PIN, OUTPUT);
  pinMode(AIN1_PIN, OUTPUT);
  pinMode(AIN2_PIN, OUTPUT);

  servo9.attach(SERVO9_PIN);
  servo10.attach(SERVO10_PIN);
  servo9.write(SERVO9_HOME);
  servo10.write(SERVO10_HOME);

  driveMotor();
  digitalWrite(STBY_PIN, HIGH);
}

void loop() {
  const unsigned long now = millis();

  updateMotor(now);
  moveServo10(now);
  printTelemetry(now);

  if (pixelsDirty) {
    pixels.show();
    pixelsDirty = false;
  }
}
