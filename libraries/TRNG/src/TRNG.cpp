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

uint32_t TRNGClass::read()
{
  uint32_t t0 = millis();
  while (RNG_GetFlagStatus(RNG_FLAG_DRDY) == RESET) {
    if (RNG_GetFlagStatus(RNG_FLAG_CECS | RNG_FLAG_SECS) != RESET || millis() - t0 > 10) {
      return 0;
    }
  }
  return RNG_GetRandomNumber();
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
