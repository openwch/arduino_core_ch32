// Shows the three low-power modes. Serial Monitor at 115200.
//   1. idle(1000): sleep mode for 1 s, millis() keeps counting.
//   2. deepSleep(): stop mode until PB0 goes from high to low (wire a button from PB0 to GND).
//   3. shutdown(): standby until a rising edge on PA0 (WKUP), then the sketch starts again.
// Created 14 December 2026 by medtty

#include <LowPower.h>

volatile bool woke = false;

void wake() {
  woke = true;
}

void setup() {
  Serial.begin(115200);
  delay(3000);  // awake for 3 s after reset: the WCH-Link can't reach a sleeping chip, so it can still upload
  LowPower.begin();
  if (LowPower.wokeFromStandby()) {
    Serial.println("Started again after standby (PA0 rising edge)");
  }

  uint32_t t0 = millis();
  LowPower.idle(1000);
  Serial.print("idle(1000) took ");
  Serial.print(millis() - t0);
  Serial.println(" ms");

  LowPower.attachInterruptWakeup(PB0, wake, FALLING);
  Serial.println("Stop mode: press the button on PB0");
  Serial.flush();
  LowPower.deepSleep();
  Serial.println(woke ? "Woke from stop mode by PB0" : "Woke from stop mode");

  Serial.println("Standby: a rising edge on PA0 starts the sketch again");
  Serial.flush();
  LowPower.shutdown();
}

void loop() {}
