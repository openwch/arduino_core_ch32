/*
  HardwareCRC: see HardwareCRC.h.
  Created 21 December 2026 by medtty
*/

#include "HardwareCRC.h"

HardwareCRCClass HardwareCRC;

void HardwareCRCClass::begin()
{
#if defined(RCC_HBPeriph_CRC)
  RCC_HBPeriphClockCmd(RCC_HBPeriph_CRC, ENABLE);
#else
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_CRC, ENABLE);
#endif
  reset();
}

void HardwareCRCClass::reset()
{
  CRC_ResetDR();
}

uint32_t HardwareCRCClass::add(uint32_t word)
{
  return CRC_CalcCRC(word);
}

uint32_t HardwareCRCClass::add(const uint32_t *words, size_t n)
{
  return CRC_CalcBlockCRC((uint32_t *)words, n);
}

uint32_t HardwareCRCClass::value()
{
  return CRC_GetCRC();
}
