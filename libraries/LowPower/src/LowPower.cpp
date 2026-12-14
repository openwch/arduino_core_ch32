/********************************** (C) COPYRIGHT *******************************
* File Name          : main.c
* Author             : WCH
* Version            : V1.0.1
* Date               : 2026/03/06
* Description        : Main program body.
*********************************************************************************
* Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
* Attention: This software (modified or not) and binary are used for
* microcontroller manufactured by Nanjing Qinheng Microelectronics.
*******************************************************************************/

/*
  LowPower library, based on the Sleep_Mode, Stop_Mode and Standby_Mode examples of the
  CH32V407 EVT (header above).
  Created 14 December 2026 by medtty
*/

#include "LowPower.h"

LowPowerClass LowPower;

#if defined(RCC_PB1Periph_PWR)
#define PWR_CLOCK_CMD() RCC_PB1PeriphClockCmd(RCC_PB1Periph_PWR, ENABLE)
#else
#define PWR_CLOCK_CMD() RCC_APB1PeriphClockCmd(RCC_APB1Periph_PWR, ENABLE)
#endif

void LowPowerClass::begin(void)
{
  PWR_CLOCK_CMD();
}

void LowPowerClass::idle(void)
{
  __WFI();
}

void LowPowerClass::idle(uint32_t ms)
{
  uint32_t start = millis();
  while (millis() - start < ms) {
    __WFI();
  }
}

void LowPowerClass::deepSleep(void)
{
  PWR_CLOCK_CMD();
  PWR_EnterSTOPMode(PWR_Regulator_LowPower, PWR_STOPEntry_WFI);
  // after stop mode the chip runs from HSI: set the clock up again as at boot
  SystemInit();
  SystemCoreClockUpdate();
}

void LowPowerClass::shutdown(void)
{
  PWR_CLOCK_CMD();
  PWR_WakeUpPinCmd(ENABLE);
  PWR_ClearFlag(PWR_FLAG_WU);
  PWR_EnterSTANDBYMode();
}

void LowPowerClass::attachInterruptWakeup(uint32_t pin, void (*callback)(void), uint32_t mode)
{
  if (mode == RISING) {
    attachInterrupt(pin, GPIO_Mode_IPD, callback, EXTI_Mode_Interrupt, EXTI_Trigger_Rising);
  } else if (mode == FALLING) {
    attachInterrupt(pin, GPIO_Mode_IPU, callback, EXTI_Mode_Interrupt, EXTI_Trigger_Falling);
  } else {
    attachInterrupt(pin, GPIO_Mode_IN_FLOATING, callback, EXTI_Mode_Interrupt, EXTI_Trigger_Rising_Falling);
  }
}

bool LowPowerClass::wokeFromStandby(bool clear)
{
  PWR_CLOCK_CMD();
  bool r = PWR_GetFlagStatus(PWR_FLAG_SB) == SET;
  if (r && clear) {
    PWR_ClearFlag(PWR_FLAG_SB);
  }
  return r;
}
