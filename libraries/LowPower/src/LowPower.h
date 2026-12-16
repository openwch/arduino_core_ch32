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
  LowPower: the sleep, stop and standby modes. Function names as in the STM32duino LowPower library.

  Based on the Sleep_Mode, Stop_Mode and Standby_Mode examples of the CH32V407 EVT (header above).
  Created 14 December 2026 by medtty
*/

#ifndef LowPower_h
#define LowPower_h

#include <Arduino.h>

#if !defined(CH32V10x) && !defined(CH32V20x) && !defined(CH32V30x) && !defined(CH32V4x7) && !defined(CH32L10x)
#error "LowPower supports CH32V10x, V20x, V30x, V4x7 and L10x."
#endif

class LowPowerClass {
  public:
    void begin(void);
    // Sleep mode: the CPU stops, peripherals and millis() keep running.
    // idle() returns at the next interrupt (SysTick wakes it every 1 ms); idle(ms) sleeps for ms.
    void idle(void);
    void idle(uint32_t ms);
    // Stop mode: every clock stops, millis() too, until a pin set with attachInterruptWakeup().
    // The system clock is set up again after the wake-up.
    void deepSleep(void);
    // Standby mode: the chip is off until a rising edge on the WKUP pin (PA0) or a reset,
    // then the sketch starts again from setup(). RAM is lost.
    void shutdown(void);
    // Wake-up from deepSleep(): an EXTI interrupt on the pin. mode: RISING (pin pulled down),
    // FALLING (pin pulled up) or CHANGE (pin floating).
    void attachInterruptWakeup(uint32_t pin, void (*callback)(void), uint32_t mode);
    // true if this start came from standby (shutdown()); clear = also clear the flag
    bool wokeFromStandby(bool clear = true);
};

extern LowPowerClass LowPower;

#endif
