#define BLYNK_TEMPLATE_ID "TMPL3T4b5Lx0W"
#define BLYNK_TEMPLATE_NAME "IoT Smart Door"
#define BLYNK_AUTH_TOKEN "z2is-lN8OVs6IpXJnqvjcV-hDQJKAweF"
#define BLYNK_PRINT Serial

#include <WiFi.h>
#include <BlynkSimpleEsp32.h>
#include <ESP32Servo.h>

char ssid[] = "Evans";
char pass[] = "123456789";

const int PIN_SERVO     = 13;
const int PIN_IR        = 34;
const int PIN_BUZZER    = 26;
const int PIN_LED_GREEN = 32; // Green LED indicates door OPEN
const int PIN_LED_RED   = 25; // Red LED indicates door CLOSED

// Active buzzer & LED polarity (HIGH = ON)
const uint8_t BUZZER_ON  = HIGH;
const uint8_t BUZZER_OFF = LOW;

// Sensor and door angles
const int IR_DETECTED_STATE = LOW;
const int ANGLE_CLOSED      = 0;
const int ANGLE_OPEN        = 92;

// Sweep and status timing
const int STEP_DELAY_MS          = 10;     // ms between step ticks
const int ANGLE_STEP             = 2;      // Degrees moved per tick
const unsigned long IR_CHECK_MS   = 100UL;  // Check IR pin every 100 ms
const unsigned long STATUS_POLL_MS = 2000L; // Periodic refresh every 2s

// Buzzer non-blocking timing
const unsigned long BEEP_ON_MS  = 120UL;
const unsigned long BEEP_OFF_MS = 140UL;

Servo garageServo;
BlynkTimer timer;

int currentAngle     = ANGLE_CLOSED;
int targetAngle      = ANGLE_CLOSED;
int lastWrittenAngle = -999;

// IR fast-reporting state
int lastIrReading       = -1;
unsigned long lastIrCheck = 0;

// Buzzer state
int remainingBeeps          = 0;
bool buzzerToneActive       = false;
unsigned long buzzerLastTgl = 0;
bool notifiedOpened         = true;
bool notifiedClosed         = true;

// Updates Green LED (OPEN) and Red LED (CLOSED)
void updateStatusLeds(bool isClosed) {
  digitalWrite(PIN_LED_GREEN, isClosed ? LOW : HIGH);
  digitalWrite(PIN_LED_RED, isClosed ? HIGH : LOW);
}

void startBeeps(int count) {
  remainingBeeps   = count;
  buzzerToneActive = true;
  buzzerLastTgl    = millis();
  digitalWrite(PIN_BUZZER, BUZZER_ON);
}

void updateBuzzer() {
  if (remainingBeeps <= 0) {
    digitalWrite(PIN_BUZZER, BUZZER_OFF);
    buzzerToneActive = false;
    return;
  }

  unsigned long now = millis();
  if (buzzerToneActive) {
    if (now - buzzerLastTgl >= BEEP_ON_MS) {
      digitalWrite(PIN_BUZZER, BUZZER_OFF);
      buzzerToneActive = false;
      buzzerLastTgl    = now;
      remainingBeeps--;
    }
  } else {
    if (now - buzzerLastTgl >= BEEP_OFF_MS) {
      digitalWrite(PIN_BUZZER, BUZZER_ON);
      buzzerToneActive = true;
      buzzerLastTgl    = now;
    }
  }
}

void checkEndpointBeeps() {
  if (currentAngle == ANGLE_OPEN) {
    if (!notifiedOpened) {
      notifiedOpened = true;
      notifiedClosed = false;
      startBeeps(1); // 1 beep when fully opened
    }
  } else if (currentAngle == ANGLE_CLOSED) {
    if (!notifiedClosed) {
      notifiedClosed = true;
      notifiedOpened = false;
      startBeeps(2); // 2 beeps when fully closed
    }
  } else {
    if (targetAngle == ANGLE_OPEN) {
      notifiedOpened = false;
    } else if (targetAngle == ANGLE_CLOSED) {
      notifiedClosed = false;
    }
  }
}

void moveServoGradually() {
  if (currentAngle < targetAngle) {
    currentAngle += ANGLE_STEP;
    if (currentAngle > targetAngle) {
      currentAngle = targetAngle;
    }
  } else if (currentAngle > targetAngle) {
    currentAngle -= ANGLE_STEP;
    if (currentAngle < targetAngle) {
      currentAngle = targetAngle;
    }
  }

  if (currentAngle != lastWrittenAngle) {
    garageServo.write(currentAngle);
    lastWrittenAngle = currentAngle;
  }

  checkEndpointBeeps();
}

void updateDoorStatus() {
  bool isClosed = (digitalRead(PIN_IR) == IR_DETECTED_STATE);
  updateStatusLeds(isClosed);

  const char* statusText = isClosed ? "CLOSED" : "OPEN";
  if (Blynk.connected()) {
    Blynk.virtualWrite(V1, statusText);
  }
}

void checkIrFast() {
  unsigned long now = millis();
  if (now - lastIrCheck < IR_CHECK_MS) {
    return;
  }
  lastIrCheck = now;

  int reading = digitalRead(PIN_IR);
  bool isClosed = (reading == IR_DETECTED_STATE);
  updateStatusLeds(isClosed);

  if (reading != lastIrReading) {
    lastIrReading = reading;
    updateDoorStatus();
  }
}

// V0: Open (1) / Close (0) switch
BLYNK_WRITE(V0) {
  int command = param.asInt();
  targetAngle = (command == 1) ? ANGLE_OPEN : ANGLE_CLOSED;
  timer.setTimeout(300L, updateDoorStatus);
}

// V2: Valve / door opening level (0% to 100%)
BLYNK_WRITE(V2) {
  int levelPercent = constrain(param.asInt(), 0, 100);
  targetAngle = map(levelPercent, 0, 100, ANGLE_CLOSED, ANGLE_OPEN);
  timer.setTimeout(300L, updateDoorStatus);
}

BLYNK_CONNECTED() {
  Blynk.syncVirtual(V0, V2);
  updateDoorStatus();
}

void setup() {
  Serial.begin(9600);
  pinMode(PIN_IR, INPUT);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT); // Green LED on GPIO 32 (OPEN)
  pinMode(PIN_LED_RED, OUTPUT);   // Red LED on GPIO 25 (CLOSED)

  digitalWrite(PIN_BUZZER, BUZZER_OFF);
  updateStatusLeds(digitalRead(PIN_IR) == IR_DETECTED_STATE);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  garageServo.setPeriodHertz(50);
  garageServo.attach(PIN_SERVO, 500, 2400);
  garageServo.write(currentAngle);
  lastWrittenAngle = currentAngle;

  Blynk.begin(BLYNK_AUTH_TOKEN, ssid, pass);

  timer.setInterval(STEP_DELAY_MS, moveServoGradually);
  timer.setInterval(STATUS_POLL_MS, updateDoorStatus);
}

void loop() {
  Blynk.run();
  timer.run();
  checkIrFast();
  updateBuzzer();
}