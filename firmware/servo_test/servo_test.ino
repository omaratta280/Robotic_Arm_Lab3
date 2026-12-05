/*
  servo_test  -  independent test of the four servos (no ROS, no serial commands needed)
  -------------------------------------------------------------------------------------
  Use it FIRST, with the horns NOT yet fixed to the arm links, to check wiring, power and
  direction of every servo.
    Servo 1 -> D9 (joint1)   Servo 2 -> D10 (joint2)   Servo 3 -> D11 (joint3)   Servo 4 -> D12 (joint4)
  Servo power from the EXTERNAL supply (>= 4 A), common GND with the Arduino.

  Sequence (repeats): all servos to 90 deg, then ONE servo at a time sweeps
  TEST_MIN..TEST_MAX and back (one at a time keeps the supply current low).
  Serial Monitor at 115200 baud prints which servo moves and its angle.
*/
#include <Servo.h>

const uint8_t N_SERVOS = 4;
const uint8_t PINS[N_SERVOS] = {9, 10, 11, 12};
const int TEST_MIN = 60;
const int TEST_MAX = 120;
const int STEP_DELAY_MS = 20;    // larger = slower

Servo servos[N_SERVOS];

void sweep(uint8_t i, int from, int to) {
  int step = (to >= from) ? 1 : -1;
  for (int a = from; a != to + step; a += step) {
    servos[i].write(a);
    if (a % 10 == 0) {
      Serial.print(F("servo "));
      Serial.print(i + 1);
      Serial.print(F(" (D"));
      Serial.print(PINS[i]);
      Serial.print(F(") angle "));
      Serial.println(a);
    }
    delay(STEP_DELAY_MS);
  }
}

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    servos[i].attach(PINS[i]);
    servos[i].write(90);
    delay(300);                  // stagger the start-up current
  }
  Serial.println(F("servo_test: all at 90 deg, then one servo at a time"));
  delay(1500);
}

void loop() {
  for (uint8_t i = 0; i < N_SERVOS; i++) {
    sweep(i, 90, TEST_MIN);
    sweep(i, TEST_MIN, TEST_MAX);
    sweep(i, TEST_MAX, 90);
    delay(700);
  }
  delay(1500);
}
