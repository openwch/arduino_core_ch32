// Sweeps a servo from 0 to 180 degrees and back.
// Servo signal wire to pin D2 (change servoPin for your board), power and ground to the servo supply.
// Created 1 December 2026 by medtty

#include <Servo.h>

const int servoPin = D2;
Servo myservo;

void setup() {
  myservo.attach(servoPin);
}

void loop() {
  for (int pos = 0; pos <= 180; pos++) {
    myservo.write(pos);
    delay(15);
  }
  for (int pos = 180; pos >= 0; pos--) {
    myservo.write(pos);
    delay(15);
  }
}
