/*
  CRC_Check: CRC-32/MPEG-2 of 4 words from the CRC unit, compared with a software CRC.
  Created 21 December 2026 by medtty
*/

#include <HardwareCRC.h>

static uint32_t softCRC(const uint32_t *w, size_t n) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < n; i++) {
    crc ^= w[i];
    for (int b = 0; b < 32; b++) {
      crc = (crc & 0x80000000) ? (crc << 1) ^ 0x04C11DB7 : crc << 1;
    }
  }
  return crc;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  const uint32_t data[4] = {0x12345678, 0x9ABCDEF0, 0x0BADF00D, 0xDEADBEEF};
  HardwareCRC.begin();
  uint32_t hw = HardwareCRC.calc(data, 4);
  uint32_t sw = softCRC(data, 4);
  Serial.print("hardware 0x");
  Serial.print(hw, HEX);
  Serial.print(", software 0x");
  Serial.print(sw, HEX);
  Serial.println(hw == sw ? "  same" : "  DIFFERENT");
}

void loop() {}
