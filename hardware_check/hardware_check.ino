/*
  Moon clock test: stops at dial 0, 30, 60, 90, 120, 150 and 180 degrees.
  At each stop it pauses and flashes each LED set once. LEDs stay off while
  the servo moves. Runs once, then returns to 0. Press reset to run again.
*/

#include <ESP32Servo.h>

// Pins (same as moon_phase_clock.ino)
const int SERVO_PIN    = 10;
const int LED_UP_PIN   = 7;
const int LED_SOON_PIN = 5;
const int LED_DOWN_PIN = 6;

// Servo calibration
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;

// Timing (milliseconds)
const int SWEEP_DELAY_MS = 20;   // per degree while moving
const int SETTLE_MS      = 500;  // let the hand stop before flashing
const int FLASH_ON_MS    = 500;
const int FLASH_GAP_MS   = 250;
const int PAUSE_MS       = 1000; // after flashing, before moving on

Servo servo;
int currentAngle = 0;            // dial angle: 0 = far left

// Reversed, as in the clock sketch: dial 0 = SERVO_MAX_US
void writeDialAngle(int angle) {
  int servoAngle = 180 - constrain(angle, 0, 180);
  int us = SERVO_MIN_US + (int)((servoAngle / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US));
  servo.writeMicroseconds(us);
}

void moveTo(int target) {
  int step = (target > currentAngle) ? 1 : -1;
  while (currentAngle != target) {
    currentAngle += step;
    writeDialAngle(currentAngle);
    delay(SWEEP_DELAY_MS);
  }
  delay(SETTLE_MS);
}

void flash(int pin) {
  digitalWrite(pin, HIGH);
  delay(FLASH_ON_MS);
  digitalWrite(pin, LOW);
  delay(FLASH_GAP_MS);
}

void setup() {
  Serial.begin(115200);

  pinMode(LED_UP_PIN, OUTPUT);
  pinMode(LED_SOON_PIN, OUTPUT);
  pinMode(LED_DOWN_PIN, OUTPUT);
  digitalWrite(LED_UP_PIN, LOW);
  digitalWrite(LED_SOON_PIN, LOW);
  digitalWrite(LED_DOWN_PIN, LOW);

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  servo.setPeriodHertz(50);
  servo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
  writeDialAngle(0);
  delay(2000);

  for (int angle = 0; angle <= 180; angle += 30) {
    moveTo(angle);
    Serial.printf("Stopped at %d degrees\n", angle);
    flash(LED_UP_PIN);
    flash(LED_SOON_PIN);
    flash(LED_DOWN_PIN);
    delay(PAUSE_MS);
  }

  moveTo(0);
  Serial.println("Test complete");
}

void loop() {
  // Nothing to do: the servo holds at 0.
}
