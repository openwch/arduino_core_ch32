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
  WWatchdog library, based on the WWDG example of the CH32V407 EVT (header above).
  Created 14 December 2026 by medtty
*/

#include "WWatchdog.h"

WWatchdogClass WWatchdog;

#if defined(RCC_PB1Periph_WWDG)
#define WWDG_CLOCK_CMD() RCC_PB1PeriphClockCmd(RCC_PB1Periph_WWDG, ENABLE)
#else
#define WWDG_CLOCK_CMD() RCC_APB1PeriphClockCmd(RCC_APB1Periph_WWDG, ENABLE)
#endif

// The counter counts down from 0x7F at PCLK1 / 4096 / prescaler and resets the chip when it
// passes 0x40 -> 0x3F, so it can count at most 64 steps.
static uint32_t pclk1(void)
{
  RCC_ClocksTypeDef clocks;
  RCC_GetClocksFreq(&clocks);
  return clocks.PCLK1_Frequency;
}

uint32_t WWatchdogClass::maxTimeout(void)
{
  return (uint32_t)((64ULL * 4096ULL * 8ULL * 1000000ULL) / pclk1());
}

bool WWatchdogClass::begin(uint32_t timeout, uint32_t window)
{
  static const uint32_t prescalers[4] = {WWDG_Prescaler_1, WWDG_Prescaler_2, WWDG_Prescaler_4, WWDG_Prescaler_8};
  uint32_t clk = pclk1();
  for (int p = 0; p < 4; p++) {
    uint64_t step = (4096ULL << p) * 1000000ULL;     // one count, in us * clk
    uint64_t steps = ((uint64_t)timeout * clk + step - 1) / step;
    if (steps == 0) {
      steps = 1;
    }
    if (steps > 64) {
      continue;
    }
    uint64_t wsteps = ((uint64_t)window * clk + step - 1) / step;
    if (wsteps >= steps) {
      wsteps = steps - 1;
    }
    _counter = 0x3F + steps;
    _timeout = (uint32_t)((steps * step) / clk);
    WWDG_CLOCK_CMD();
    WWDG_SetPrescaler(prescalers[p]);
    WWDG_SetWindowValue(window ? _counter - wsteps : 0x7F);
    WWDG_Enable(_counter);
    WWDG_ClearFlag();
    _enabled = true;
    return true;
  }
  return false;
}

void WWatchdogClass::reload(void)
{
  WWDG_SetCounter(_counter);
}

bool WWatchdogClass::isReset(bool clear)
{
  bool r = RCC_GetFlagStatus(RCC_FLAG_WWDGRST) == SET;
  if (r && clear) {
    clearReset();
  }
  return r;
}

void WWatchdogClass::clearReset(void)
{
  RCC_ClearFlag();    // clears every reset flag
}
