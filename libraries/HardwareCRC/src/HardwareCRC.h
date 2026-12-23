/*
  HardwareCRC: CRC-32/MPEG-2 (polynomial 0x04C11DB7, start 0xFFFFFFFF, no reflection, no final
  XOR) from the chip's CRC unit. The unit takes 32-bit words; the bytes of a word go in as
  the CPU stores them (little-endian). Based on the CRC_Calculation example of the CH32V407 EVT.
  Created 21 December 2026 by medtty
*/

#ifndef HardwareCRC_h
#define HardwareCRC_h

#include <Arduino.h>

#if defined(CH32V00x) || defined(CH32VM00X) || defined(CH32X035)
#error "HardwareCRC: this chip has no CRC unit"
#endif

class HardwareCRCClass {
  public:
    void begin();                                     // clock on, start value
    void reset();                                     // start a new CRC
    uint32_t add(uint32_t word);                      // add one word, returns the CRC so far
    uint32_t add(const uint32_t *words, size_t n);    // add n words
    uint32_t value();
    uint32_t calc(const uint32_t *words, size_t n) { reset(); return add(words, n); }
};

extern HardwareCRCClass HardwareCRC;

#endif
