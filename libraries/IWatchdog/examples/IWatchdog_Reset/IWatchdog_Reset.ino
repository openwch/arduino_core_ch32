// Starts the watchdog with a 2 s timeout and feeds it for 5 s, then stops feeding it:
// the chip resets and prints that the watchdog did it. Serial Monitor at 115200.
// Created 1 December 2026 by medtty

#include <IWatchdog.h>

void setup() {
  Serial.begin(115200);
  delay(500);
  if (IWatchdog.isReset(true)) {
    Serial.println("Reset by the watchdog");
  }
  IWatchdog.begin(2000000);    // 2 s
  Serial.println("Watchdog started, feeding it for 5 s");
}

void loop() {
  if (millis() < 5000) {
    IWatchdog.reload();
  }
  delay(100);
}
