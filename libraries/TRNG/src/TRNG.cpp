/********************************** (C) COPYRIGHT *******************************
* File Name          : main.c
* Author             : WCH
* Version            : V1.0.0
* Date               : 2025/12/01
* Description        : Main program body.
*********************************************************************************
* Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
* Attention: This software (modified or not) and binary are used for
* microcontroller manufactured by Nanjing Qinheng Microelectronics.
*******************************************************************************/

/*
  TRNG library, based on the RNG example of the CH32V407 EVT (header above).
  Modified 18 November 2026 by medtty: made it an Arduino library for the V30x and V4x7
  Modified 23 December 2026 by medtty: read() combines 32 raw numbers, skips zeros and restarts the RNG after a seed error
*/

#include "TRNG.h"

TRNGClass TRNG;

static void rngClock(FunctionalState state)
{
#if defined(CH32V4x7)
  RCC_HBPeriphClockCmd(RCC_HBPeriph_RNG, state);
#else
  RCC_AHBPeriphClockCmd(RCC_AHBPeriph_RNG, state);
#endif
}

void TRNGClass::begin()
{
  rngClock(ENABLE);
  RNG_Cmd(ENABLE);
}

void TRNGClass::end()
{
  RNG_Cmd(DISABLE);
  rngClock(DISABLE);
}

// One number from the RNG, as it is. Measured on the V303, V307 and V407: slightly biased, and the same
// numbers come back often, so read() mixes many (16 were still too few on the V407).
static uint32_t rawNumber()
{
  uint32_t t0 = millis();
  while (millis() - t0 <= 10) {
    uint32_t value = 0;
    if (RNG_GetFlagStatus(RNG_FLAG_DRDY) != RESET) {
      value = RNG_GetRandomNumber();
    }
    if (RNG_GetITStatus(RNG_IT_SEI) != RESET) {
      // seed error: this number can't be used; clear the flag and restart, as in the reference manual
      RNG_ClearITPendingBit(RNG_IT_SEI);
      RNG_Cmd(DISABLE);
      RNG_Cmd(ENABLE);
    } else if (value != 0) {  // measured on the V303: about 1 read in 1000 is 0 with no error flag
      return value;
    }
  }
  return 0;
}

uint32_t TRNGClass::read()
{
  uint32_t value = 0;
  for (int i = 0; i < 32; i++) {
    uint32_t raw = rawNumber();
    if (raw == 0) {
      return 0;
    }
    value = ((value << 7) | (value >> 25)) ^ raw;  // rotated, so one bit's bias doesn't add up
  }
  return value;
}

long TRNGClass::random(long howbig)
{
  if (howbig <= 0) {
    return 0;
  }
  return read() % (uint32_t)howbig;
}

long TRNGClass::random(long howsmall, long howbig)
{
  if (howsmall >= howbig) {
    return howsmall;
  }
  return random(howbig - howsmall) + howsmall;
}
