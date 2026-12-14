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
  WWatchdog: the window watchdog (WWDG). The sketch must call reload() before the timeout,
  and, when a window is set, not before the window opens. Either mistake resets the chip.

  Based on the WWDG example of the CH32V407 EVT (header above).
  Created 14 December 2026 by medtty
*/

#ifndef WWatchdog_h
#define WWatchdog_h

#include <Arduino.h>

class WWatchdogClass {
  public:
    // timeout: us until the reset if reload() is not called
    // window: us after reload() during which reload() is not allowed yet (0 = no window)
    // Returns false if the timeout is longer than the WWDG can count (see maxTimeout()).
    bool begin(uint32_t timeout, uint32_t window = 0);
    void reload(void);
    uint32_t getTimeout(void) { return _timeout; }      // the timeout really used, in us
    uint32_t maxTimeout(void);                           // longest timeout at this PCLK1, in us
    bool isEnabled(void) { return _enabled; }
    bool isReset(bool clear = false);                    // was the last reset done by the WWDG?
    void clearReset(void);
  private:
    bool _enabled = false;
    uint8_t _counter = 0x7F;
    uint32_t _timeout = 0;
};

extern WWatchdogClass WWatchdog;

#endif
