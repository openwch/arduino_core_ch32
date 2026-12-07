// Sets the date and time once, then prints them every second, with an alarm 10 s later.
// Press reset: the time keeps running (the RTC lives in the backup domain). Serial Monitor at 115200.
// For the CH32V10x, V20x, V30x, L10x and V4x7.
// Created 1 December 2026 by medtty

#include <RTC.h>

volatile bool alarmFired = false;

void onAlarm() {
  alarmFired = true;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Rtc.begin();
  Serial.print("clock: ");
  Serial.println(Rtc.isLSE() ? "32.768 kHz crystal" : "LSI (no crystal, not accurate)");
  if (!Rtc.wasRunning()) {
    Rtc.setTime(2026, 12, 1, 12, 0, 0);
  }
  Rtc.setAlarmEpoch(Rtc.getEpoch() + 10, onAlarm);
}

void loop() {
  struct tm t;
  Rtc.getTime(&t);
  char buf[32];
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d",
           t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec);
  Serial.println(buf);
  if (alarmFired) {
    alarmFired = false;
    Serial.println("alarm!");
  }
  delay(1000);
}
