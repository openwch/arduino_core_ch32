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
  Modified 23 December 2026 by medtty: fixed the build on the V30x
*/

// The hardware random number generator of the CH32V30x and CH32V4x7.
#pragma once

#include <Arduino.h>

#if !defined(CH32V30x) && !defined(CH32V4x7)
#error "TRNG needs a chip with a hardware RNG (CH32V30x or CH32V4x7)"
#endif

#if defined(CH32V30x)
#include "ch32v30x_rng.h"  // not in the V30x conf.h
#endif

class TRNGClass {
public:
  void begin();
  void end();
  // 32 random bits; 0 if the RNG reports a clock or seed error (then call begin() again)
  uint32_t read();
  // like Arduino's random(): [0, howbig) and [howsmall, howbig)
  long random(long howbig);
  long random(long howsmall, long howbig);
};

extern TRNGClass TRNG;
