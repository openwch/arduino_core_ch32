/*
  StartCounter: counts how often the board has started and keeps the number in flash.
  Press reset, or switch the power off and on: the number goes up.
  Created 23 December 2026 by medtty
*/

#include <FlashStore.h>

FlashStore store;

void setup() {
  Serial.begin(115200);
  delay(500);
  store.begin("counter");
  uint32_t starts = store.get("starts", (uint32_t)0) + 1;
  store.put("starts", starts);
  Serial.print("Start number ");
  Serial.println(starts);
}

void loop() {}
