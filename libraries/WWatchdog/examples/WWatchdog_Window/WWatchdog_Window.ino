// Starts the window watchdog with a 10 ms timeout and a 3 ms window, and feeds it every 5 ms.
// After 3 s it feeds it too early (1 ms after the last feed): the chip resets and prints that
// the window watchdog did it. Serial Monitor at 115200.
// Created 14 December 2026 by medtty

#include <WWatchdog.h>

void setup() {
  Serial.begin(115200);
  delay(500);
  if (WWatchdog.isReset(true)) {
    Serial.println("Reset by the window watchdog");
  }
  Serial.print("Longest timeout at this clock: ");
  Serial.print(WWatchdog.maxTimeout());
  Serial.println(" us");
  if (!WWatchdog.begin(10000, 3000)) {
    Serial.println("10 ms is too long for the WWDG at this clock");
    while (1);
  }
  Serial.print("Window watchdog started, timeout ");
  Serial.print(WWatchdog.getTimeout());
  Serial.println(" us");
}

void loop() {
  static uint32_t last = millis();
  if (millis() < 3000) {
    if (millis() - last >= 5) {
      last = millis();
      WWatchdog.reload();
    }
  } else {
    WWatchdog.reload();
    Serial.println("Feeding too early now");
    Serial.flush();
    WWatchdog.reload();
    delay(1);
    WWatchdog.reload();     // inside the window: resets the chip
    while (1);
  }
}
