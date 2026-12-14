#include <Arduino.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>

constexpr uint8_t BUTTON_PIN = 7;
constexpr uint8_t SERVO9_PIN = 9;
constexpr uint8_t SERVO10_PIN = 10;
constexpr uint8_t POT_PIN = A2;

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
constexpr int BACKUP_LOW = 100;
constexpr int BACKUP_HIGH = 900;
constexpr int BIN_COUNT = 9;
constexpr int NO_BIN = -1;
constexpr float NO_DISTANCE = -1.0f;
constexpr int NO_REPRESENTATIVE = -1;
constexpr unsigned long POT_SAMPLE_MS = 10;
constexpr unsigned long TELEMETRY_MS = 100;

// 서보 및 버튼
constexpr int SERVO9_HOME = 0;
constexpr int SERVO10_HOME = 90;
constexpr unsigned long DEBOUNCE_MS = 30;
constexpr unsigned long MOTION_MS = 3000;
constexpr unsigned long RETURN_HOME_MS = 500;

enum class ServoState { Idle, Running, ReturningHome };

Servo servo9;
Servo servo10;
ServoState servoState = ServoState::Idle;
Adafruit_NeoPixel pixels(PIXEL_COUNT, PIXEL_PIN, NEO_GRBW + NEO_KHZ800);

bool lastRawButton = HIGH;
bool stableButton = HIGH;
unsigned long rawChangedAt = 0;
unsigned long servoStateStartedAt = 0;

bool motorForward = true;
bool motorReversing = false;
bool potWasOutside = false;
bool reversalRequestedForExcursion = false;
unsigned long motorPausedAt = 0;
unsigned long lastPotSampleAt = 0;
unsigned long lastTelemetryAt = 0;

// 단위: 0.1 cm. 예: 301은 30.1 cm
int representativeTenths[BIN_COUNT];
float visitMinCm = NO_DISTANCE;
int activeBin = NO_BIN;
bool pixelsDirty = false;

uint32_t distanceColor(int tenths) {
  if (tenths == NO_REPRESENTATIVE)
    return pixels.Color(0, 0, 0, 0);
  if (tenths > 300)
    return pixels.Color(0, 255, 0, 0); // 초록
  if (tenths > 200)
    return pixels.Color(255, 255, 0, 0); // 노랑
  return pixels.Color(255, 0, 0, 0);     // 빨강
}

int angleBin(int adc) {
  if (adc < POT_LOW || adc > POT_HIGH)
    return NO_BIN;

  // ADC 853 → 0°, ADC 170 → 180°
  const int bin = (POT_HIGH - adc) * BIN_COUNT / (POT_HIGH - POT_LOW);
  return (bin < BIN_COUNT) ? bin : BIN_COUNT - 1;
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
      // 구간 0~8 → LED 8~0. 배열과 시리얼 출력 순서는 그대로.
      const int ledIndex = BIN_COUNT - 1 - activeBin;
      pixels.setPixelColor(ledIndex, newColor);
      pixelsDirty = true;
    }

    representativeTenths[activeBin] = newTenths;
  }

  activeBin = nextBin;
  visitMinCm = NO_DISTANCE;
}

void driveMotor() {
  digitalWrite(AIN1_PIN, motorForward ? HIGH : LOW);
  digitalWrite(AIN2_PIN, motorForward ? LOW : HIGH);
  analogWrite(PWMA_PIN, MOTOR_PWM);
}

void updateMotor(unsigned long now) {
  if (motorReversing && now - motorPausedAt >= MOTOR_PAUSE_MS) {
    motorForward = !motorForward;
    driveMotor();
    motorReversing = false;
  }

  if (now - lastPotSampleAt < POT_SAMPLE_MS)
    return;

  lastPotSampleAt = now;
  const int potValue = analogRead(POT_PIN);
  updateActiveBin(potValue);

  const bool outside = potValue < POT_LOW || potValue > POT_HIGH;
  const bool crossedMainLimit = outside && !potWasOutside;
  const bool beyondBackupLimit = potValue < BACKUP_LOW || potValue > BACKUP_HIGH;

  if (!outside) {
    reversalRequestedForExcursion = false;
  }

  if (!motorReversing && !reversalRequestedForExcursion &&
      (crossedMainLimit || beyondBackupLimit)) {
    analogWrite(PWMA_PIN, 0);
    motorPausedAt = now;
    motorReversing = true;
    reversalRequestedForExcursion = true;
  }

  potWasOutside = outside;
}

void writeServos(int angle9, int angle10) {
  servo9.write(angle9);
  servo10.write(angle10);
}

int interpolateAngle(int from, int to, unsigned long elapsed, unsigned long duration) {
  if (elapsed >= duration)
    return to;

  return from +
         static_cast<long>(to - from) * static_cast<long>(elapsed) / static_cast<long>(duration);
}

void updateServos(unsigned long now) {
  const bool rawButton = digitalRead(BUTTON_PIN);

  if (rawButton != lastRawButton) {
    lastRawButton = rawButton;
    rawChangedAt = now;
  }

  if (rawButton != stableButton && now - rawChangedAt >= DEBOUNCE_MS) {
    stableButton = rawButton;
    if (stableButton == LOW && servoState == ServoState::Idle) {
      servoState = ServoState::Running;
      servoStateStartedAt = now;
    }
  }

  const unsigned long t = now - servoStateStartedAt;

  if (servoState == ServoState::Running) {
    if (t >= MOTION_MS) {
      writeServos(90, 0);
      servoState = ServoState::ReturningHome;
      servoStateStartedAt = now;
      return;
    }

    int angle9;
    if (t < 1000) {
      angle9 = interpolateAngle(0, 180, t, 1000);
    } else if (t < 2000) {
      angle9 = interpolateAngle(180, 0, t - 1000, 1000);
    } else {
      angle9 = interpolateAngle(0, 90, t - 2000, 1000);
    }

    const int angle10 =
        (t < 1500) ? interpolateAngle(90, 180, t, 1500) : interpolateAngle(180, 0, t - 1500, 1500);

    writeServos(angle9, angle10);
  } else if (servoState == ServoState::ReturningHome) {
    writeServos(interpolateAngle(90, SERVO9_HOME, t, RETURN_HOME_MS),
                interpolateAngle(0, SERVO10_HOME, t, RETURN_HOME_MS));

    if (t >= RETURN_HOME_MS) {
      servoState = ServoState::Idle;
    }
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
  pinMode(BUTTON_PIN, INPUT_PULLUP);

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
  writeServos(SERVO9_HOME, SERVO10_HOME);

  driveMotor();
  digitalWrite(STBY_PIN, HIGH);
}

void loop() {
  const unsigned long now = millis();

  updateMotor(now);
  updateServos(now);
  printTelemetry(now);

  if (pixelsDirty) {
    pixels.show();
    pixelsDirty = false;
  }
}
