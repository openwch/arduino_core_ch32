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
  IWatchdog: the independent watchdog (IWDG). If the sketch doesn't call reload() within the timeout,
  the chip resets. Same API as the STM32duino IWatchdog library.

  Based on the IWDG example of the CH32V407 EVT (header above).
  Modified 1 December 2026 by medtty: made it an Arduino library for every series
*/

#ifndef IWatchdog_h
#define IWatchdog_h

#include <Arduino.h>

// The IWDG runs from the LSI clock (typical value; the real one varies with the chip, about +-40 %)
#if defined(CH32V00x) || defined(CH32VM00X)
#define IWDG_LSI_HZ 128000
#elif defined(CH32X035)
#define IWDG_LSI_HZ 46875     // HSI / 1024
#else
#define IWDG_LSI_HZ 40000
#endif

// timeout range in microseconds: prescaler 4 x 1 count up to prescaler 256 x 4096 counts
#define IWDG_TIMEOUT_MIN ((4UL * 1000000UL) / IWDG_LSI_HZ)
#define IWDG_TIMEOUT_MAX ((uint32_t)((256ULL * 4096ULL * 1000000ULL) / IWDG_LSI_HZ))

class IWatchdogClass {
  public:
    void begin(uint32_t timeout, uint32_t window = 0);   // timeout in us; window: not on CH32, ignored
    void set(uint32_t timeout, uint32_t window = 0);
    void get(uint32_t *timeout, uint32_t *window = NULL);
    void reload(void);
    bool isEnabled(void) { return _enabled; }
    bool isReset(bool clear = false);                     // was the last reset done by the watchdog?
    void clearReset(void);
  private:
    bool _enabled = false;
    uint32_t _timeout = 0;
};

extern IWatchdogClass IWatchdog;

#endif
