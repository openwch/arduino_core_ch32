/*
  TwoTimers: one TickTimer sets a flag every second, another stops it after 5.5 s.
  Created 23 December 2026 by medtty
*/

#include <TickTimer.h>

TickTimer second, limit;
volatile bool newSecond = false;

void onSecond() {
  newSecond = true;  // runs in an interrupt: only set a flag
}

void onLimit() {
  second.stop();
}

void setup() {
  Serial.begin(115200);
  second.every(1000, onSecond);
  limit.after(5500, onLimit);
}

void loop() {
  if (newSecond) {
    newSecond = false;
    Serial.print("ms ");
    Serial.println(millis());
  }
}
