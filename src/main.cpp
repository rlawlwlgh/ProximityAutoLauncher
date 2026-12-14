#include <Arduino.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>
#include <string.h>

// D7 버튼, D8 릴레이, A3 부저
constexpr uint8_t BUTTON_PIN = 7;
constexpr uint8_t RELAY_PIN = 8;
constexpr uint8_t BUZZER_PIN = A3;
constexpr unsigned long BUTTON_DEBOUNCE_MS = 30;
constexpr unsigned long BEEP_PERIOD_MS = 3000;
constexpr unsigned long BEEP_LENGTH_MS = 100;
constexpr bool PASSIVE_BUZZER = true;
constexpr unsigned long BUZZER_HALF_PERIOD_US = 500;

// 환경 센서
constexpr uint8_t DHT_PIN = A1;
constexpr uint8_t LIGHT_PIN = A5;
constexpr int LIGHT_THRESHOLD = 512;
constexpr unsigned long ENV_SAMPLE_MS = 2000;

// 서보 및 가변저항
constexpr uint8_t SERVO9_PIN = 9;
constexpr uint8_t SERVO10_PIN = 10;
constexpr uint8_t POT_PIN = A2;
constexpr int SERVO9_HOME = 0;
constexpr int SERVO9_STEP_DEG = 14;
constexpr int SERVO9_MAX_DEG = 180;
constexpr int SERVO10_HOME = 90;
constexpr unsigned long SERVO10_STEP_MS = 20;
constexpr int SERVO10_STEP_DEG = 6;

// HC-SR04
constexpr uint8_t TRIG_PIN = A0;
constexpr uint8_t ECHO_PIN = 12;
constexpr unsigned long ECHO_TIMEOUT_US = 25000;

// NeoPixel: LED 0~8은 거리, LED 9~15는 7버튼 상태
constexpr uint8_t PIXEL_PIN = 11;
constexpr uint8_t PIXEL_COUNT = 16;
constexpr uint8_t PIXEL_BRIGHTNESS = 32;
constexpr uint8_t STATUS_LED_FIRST = 9;
constexpr unsigned long STATUS_BLINK_MS = 500;

// TB6612FNG
constexpr uint8_t PWMA_PIN = 3;
constexpr uint8_t AIN2_PIN = 4;
constexpr uint8_t AIN1_PIN = 5;
constexpr uint8_t STBY_PIN = 6;
constexpr uint8_t MOTOR_PWM = 120;
constexpr unsigned long MOTOR_PAUSE_MS = 100;

// 각도 구간 및 거리 기록
constexpr int POT_LOW = 170;
constexpr int POT_HIGH = 853;
constexpr int BIN_COUNT = 9;
constexpr int NO_BIN = -1;
constexpr float NO_DISTANCE = -1.0f;
constexpr int NO_REPRESENTATIVE = -1;
constexpr int RED_LIMIT_TENTHS = 200;    // 20.0cm 이하: 최솟값 비교 대상
constexpr int YELLOW_LIMIT_TENTHS = 300; // 30.0cm
constexpr unsigned long POT_SAMPLE_MS = 50;
constexpr unsigned long TELEMETRY_MS = 100;

Servo servo9;
Servo servo10;
Adafruit_NeoPixel pixels(PIXEL_COUNT, PIXEL_PIN, NEO_GRBW + NEO_KHZ800);
DHT dht(DHT_PIN, DHT22);

enum class MotorDirection { motorForward, motorBackward };

MotorDirection motorDirection = MotorDirection::motorForward;
MotorDirection requestedMotorDirection = MotorDirection::motorForward;

bool motorReversing = false;
unsigned long motorPausedAt = 0;
unsigned long lastPotSampleAt = 0;
unsigned long lastTelemetryAt = 0;
unsigned long lastEnvSampleAt = 0;

float latestTemperatureC = NAN;
float latestHumidity = NAN;
int latestLightAdc = 0;

// status 응답에는 마지막 초음파 측정 시점의 P와 D를 사용
int latestAdcAtTrigger = 0;
unsigned long latestEchoUs = 0;
bool hasUltrasonicSample = false;

int representativeTenths[BIN_COUNT];  // MIN20 표시 및 LED 색상 비교용
float representativeMinCm[BIN_COUNT]; // 반올림 전 거리: D10 목표 비교용
int representativeMinAdc[BIN_COUNT];  // 구간 최솟값 측정 시점의 A2 값

float visitMinCm = NO_DISTANCE;
int visitMinAdc = 0;
int activeBin = NO_BIN;
bool pixelsDirty = false;

bool statusLedsOn = false;
unsigned long statusLedsChangedAt = 0;

int servo9CommandAngle = SERVO9_HOME;
int servo10TargetBin = NO_BIN;
int servo10TargetAngle = SERVO10_HOME;
int servo10CommandAngle = SERVO10_HOME;
unsigned long lastServo10StepAt = 0;

// false: 7버튼 꺼짐 / true: 7버튼 켜짐
bool featuresEnabled = false;
bool lastRawButton = HIGH;
bool stableButton = HIGH;
unsigned long buttonChangedAt = 0;

unsigned long beepStartedAt = 0;
unsigned long lastBuzzerEdgeUs = 0;
bool buzzerLevel = LOW;

void updateServo10Target();

void setStatusLeds(bool on) {
  if (statusLedsOn == on)
    return;

  statusLedsOn = on;
  const uint32_t color = on ? pixels.Color(255, 0, 0, 0) : pixels.Color(0, 0, 0, 0);

  for (uint8_t i = STATUS_LED_FIRST; i < PIXEL_COUNT; ++i) {
    pixels.setPixelColor(i, color);
  }

  pixelsDirty = true;
}

void setFeaturesEnabled(bool enabled, unsigned long now) {
  if (featuresEnabled == enabled)
    return;

  featuresEnabled = enabled;
  digitalWrite(RELAY_PIN, enabled ? HIGH : LOW); // 릴레이 H 점퍼

  servo9CommandAngle = SERVO9_HOME;
  servo9.write(servo9CommandAngle);

  // 꺼짐: 90°로 복귀. 켜짐: 저장된 측정값으로 목표를 다시 계산.
  servo10TargetBin = NO_BIN;
  servo10TargetAngle = SERVO10_HOME;
  if (enabled) {
    updateServo10Target();
  }

  beepStartedAt = now;
  lastBuzzerEdgeUs = micros();
  buzzerLevel = enabled ? HIGH : LOW;
  digitalWrite(BUZZER_PIN, buzzerLevel);

  statusLedsChangedAt = now;
  setStatusLeds(enabled);

  Serial.println(enabled ? F("Activated") : F("Deactivated"));
}

void updateStatusLeds(unsigned long now) {
  if (!featuresEnabled)
    return;
  if (now - statusLedsChangedAt < STATUS_BLINK_MS)
    return;

  statusLedsChangedAt = now;
  setStatusLeds(!statusLedsOn);
}

void updateButton(unsigned long now) {
  const bool raw = digitalRead(BUTTON_PIN);

  if (raw != lastRawButton) {
    lastRawButton = raw;
    buttonChangedAt = now;
  }

  if (raw != stableButton && now - buttonChangedAt >= BUTTON_DEBOUNCE_MS) {
    stableButton = raw;
    if (stableButton == LOW) {
      setFeaturesEnabled(!featuresEnabled, now);
    }
  }
}

void updateBuzzer(unsigned long now) {
  if (!featuresEnabled)
    return;

  unsigned long elapsed = now - beepStartedAt;
  if (elapsed >= BEEP_PERIOD_MS) {
    beepStartedAt += (elapsed / BEEP_PERIOD_MS) * BEEP_PERIOD_MS;
    elapsed = now - beepStartedAt;
  }

  const bool sounding = elapsed < BEEP_LENGTH_MS;

  if (!sounding || !PASSIVE_BUZZER) {
    const bool level = sounding ? HIGH : LOW;
    if (level != buzzerLevel) {
      buzzerLevel = level;
      digitalWrite(BUZZER_PIN, buzzerLevel);
    }
    return;
  }

  // tone()을 쓰지 않아 D3 모터 PWM 설정을 유지
  const unsigned long nowUs = micros();
  if (nowUs - lastBuzzerEdgeUs >= BUZZER_HALF_PERIOD_US) {
    lastBuzzerEdgeUs = nowUs;
    buzzerLevel = !buzzerLevel;
    digitalWrite(BUZZER_PIN, buzzerLevel);
  }
}

bool passiveBeepInProgress(unsigned long now) {
  return PASSIVE_BUZZER && featuresEnabled && now - beepStartedAt < BEEP_LENGTH_MS;
}

bool isRedDistance(int tenths) {
  // 기존 서보 추적 조건과 동일: 유효한 20.0cm 이하 값
  return tenths != NO_REPRESENTATIVE && tenths <= RED_LIMIT_TENTHS;
}

uint32_t distanceColor(int tenths) {
  if (tenths == NO_REPRESENTATIVE)
    return pixels.Color(0, 0, 0, 0);
  if (tenths > YELLOW_LIMIT_TENTHS)
    return pixels.Color(0, 255, 0, 0);
  if (tenths > RED_LIMIT_TENTHS)
    return pixels.Color(255, 255, 0, 0);
  return pixels.Color(255, 96, 0, 0); // 20.0cm 이하의 기본색: 주황
}

void refreshDistanceLeds() {
  static int previousRedBin = NO_BIN;
  int bestBin = NO_BIN;
  int bestTenths = RED_LIMIT_TENTHS + 1;

  for (int i = 0; i < BIN_COUNT; ++i) {
    const int tenths = representativeTenths[i];
    const int ledIndex = BIN_COUNT - 1 - i; // 구간 0~8 → LED 8~0

    // 기존 빨간 LED도 현재 거리의 기본색으로 되돌림
    pixels.setPixelColor(ledIndex, distanceColor(tenths));

    if (!isRedDistance(tenths))
      continue;

    // MIN20 표시값으로 비교. 동점이면 이전 빨간 구간 유지.
    if (tenths < bestTenths || (tenths == bestTenths && i == previousRedBin)) {
      bestTenths = tenths;
      bestBin = i;
    }
  }

  if (bestBin != NO_BIN) {
    const int ledIndex = BIN_COUNT - 1 - bestBin;
    pixels.setPixelColor(ledIndex, pixels.Color(255, 0, 0, 0));
  }

  previousRedBin = bestBin;
  pixelsDirty = true;
}

int angleBin(int adc) {
  if (adc < POT_LOW || adc > POT_HIGH)
    return NO_BIN;

  // ADC 853 → 0°, ADC 170 → 180°
  const int bin = (POT_HIGH - adc) * BIN_COUNT / (POT_HIGH - POT_LOW);
  return (bin < BIN_COUNT) ? bin : BIN_COUNT - 1;
}

void updateServo10Target() {
  if (!featuresEnabled)
    return;

  int bestBin = NO_BIN;
  float bestCm = 0.0f;

  for (int i = 0; i < BIN_COUNT; ++i) {
    if (!isRedDistance(representativeTenths[i]))
      continue;

    // D10은 기존처럼 반올림 전 거리로 비교
    const float distanceCm = representativeMinCm[i];
    if (bestBin == NO_BIN || distanceCm < bestCm ||
        (distanceCm == bestCm && i == servo10TargetBin)) {
      bestBin = i;
      bestCm = distanceCm;
    }
  }

  if (bestBin == NO_BIN) {
    servo10TargetBin = NO_BIN;
    return;
  }

  constexpr long adcSpan = POT_HIGH - POT_LOW;
  const long scaledAngle = (POT_HIGH - representativeMinAdc[bestBin]) * 180L;
  const int measuredAngle = static_cast<int>((scaledAngle + adcSpan / 2) / adcSpan);

  // 최솟값 측정 시점의 각도를 사용하며 D10의 방향 반전은 유지
  servo10TargetAngle = 180 - measuredAngle;
  servo10TargetBin = bestBin;
}

void advanceServo9OnUpdate() {
  if (!featuresEnabled || servo10TargetBin == NO_BIN)
    return;
  if (!isRedDistance(representativeTenths[servo10TargetBin]))
    return;
  if (servo9CommandAngle >= SERVO9_MAX_DEG)
    return;

  const int nextAngle = servo9CommandAngle + SERVO9_STEP_DEG;
  servo9CommandAngle = min(nextAngle, SERVO9_MAX_DEG);
  servo9.write(servo9CommandAngle);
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

  // 구간을 벗어날 때 거리 최솟값과 그때의 A2 값을 함께 확정
  if (activeBin != NO_BIN && visitMinCm != NO_DISTANCE) {
    const int newTenths = static_cast<int>(visitMinCm * 10.0f + 0.5f);

    representativeTenths[activeBin] = newTenths;
    representativeMinCm[activeBin] = visitMinCm;
    representativeMinAdc[activeBin] = visitMinAdc;

    refreshDistanceLeds();
    updateServo10Target();
    advanceServo9OnUpdate();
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

void updateEnvironment(unsigned long now) {
  if (now - lastEnvSampleAt < ENV_SAMPLE_MS)
    return;
  if (passiveBeepInProgress(now))
    return;

  lastEnvSampleAt = now;
  latestHumidity = dht.readHumidity();
  latestTemperatureC = dht.readTemperature();
  latestLightAdc = analogRead(LIGHT_PIN);
}

void updateUltrasonic(unsigned long now) {
  if (now - lastTelemetryAt < TELEMETRY_MS)
    return;
  if (passiveBeepInProgress(now))
    return;

  lastTelemetryAt = now;

  latestAdcAtTrigger = analogRead(POT_PIN);
  updateActiveBin(latestAdcAtTrigger);

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  latestEchoUs = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  hasUltrasonicSample = true;

  const float distanceCm = latestEchoUs * 0.0343f / 2.0f;

  if (latestEchoUs != 0 && activeBin != NO_BIN && distanceCm >= 2.0f && distanceCm <= 400.0f &&
      (visitMinCm == NO_DISTANCE || distanceCm < visitMinCm)) {
    visitMinCm = distanceCm;
    visitMinAdc = latestAdcAtTrigger;
  }
}

void printStatus() {
  Serial.print(F("Temp: "));
  if (isnan(latestTemperatureC)) {
    Serial.print(F("--"));
  } else {
    Serial.print(latestTemperatureC, 1);
  }

  Serial.print(F(" C | Humidity: "));
  if (isnan(latestHumidity)) {
    Serial.print(F("--"));
  } else {
    Serial.print(latestHumidity, 1);
  }

  Serial.print(F(" %RH | Light: "));
  Serial.print(latestLightAdc >= LIGHT_THRESHOLD ? F("Bright") : F("dark"));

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

  Serial.print(F("] | P: "));
  if (hasUltrasonicSample) {
    Serial.print(latestAdcAtTrigger);
  } else {
    Serial.print(F("--"));
  }

  Serial.print(F(" | D: "));
  if (!hasUltrasonicSample) {
    Serial.println(F("--"));
  } else if (latestEchoUs == 0) {
    Serial.println(F("timeout"));
  } else {
    Serial.print(latestEchoUs * 0.0343f / 2.0f, 1);
    Serial.println(F(" cm"));
  }
}

void updateSerialCommand() {
  static char command[7]; // "status" 6글자 + 문자열 끝 '\0'
  static uint8_t length = 0;
  static bool overflow = false;

  // 수동 부저가 울리는 동안에는 시리얼 처리를 잠시 미룸
  if (passiveBeepInProgress(millis()))
    return;

  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());

    if (c == '\r' || c == '\n') {
      command[length] = '\0';

      const bool isStatus = !overflow && strcmp(command, "status") == 0;
      const bool turnOn = !overflow && strcmp(command, "on") == 0;
      const bool turnOff = !overflow && strcmp(command, "off") == 0;

      length = 0;
      overflow = false;

      if (isStatus) {
        printStatus();
        return;
      }

      if (turnOn && !featuresEnabled) {
        setFeaturesEnabled(true, millis());
        return;
      }

      if (turnOff && featuresEnabled) {
        setFeaturesEnabled(false, millis());
        return;
      }

      // 빈 줄, 알 수 없는 명령, 현재 상태와 같은 명령은 무시
    } else if (!overflow) {
      if (length < sizeof(command) - 1) {
        command[length++] = c;
      } else {
        overflow = true;
      }
    }
  }
}

void setup() {
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  digitalWrite(RELAY_PIN, LOW);
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);

  Serial.begin(9600);

  dht.begin();
  lastEnvSampleAt = millis();
  pinMode(LIGHT_PIN, INPUT);
  latestLightAdc = analogRead(LIGHT_PIN);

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

  updateButton(now);
  updateBuzzer(now);
  updateStatusLeds(now);
  updateMotor(now);

  // 꺼짐 상태에서도 실행해야 D10이 90°로 복귀함
  moveServo10(now);

  updateEnvironment(now);
  updateUltrasonic(millis());
  updateSerialCommand();

  if (pixelsDirty) {
    pixels.show();
    pixelsDirty = false;
  }
}
