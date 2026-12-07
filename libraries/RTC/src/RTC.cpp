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
  RTC library, based on the RTC_Calendar example of the CH32V407 EVT (header above).
  Modified 1 December 2026 by medtty: made it an Arduino library for every series with an RTC
  Modified 7 December 2026 by medtty: fixed the L10x build
*/

#include "RTC.h"

// the V4x7 and L10x SDKs call the APB1 bus PB1
#if defined(CH32V4x7) || defined(CH32L10x)
#define RTC_DOMAIN_CLOCKS (RCC_PB1Periph_PWR | RCC_PB1Periph_BKP)
#define RTC_DOMAIN_CLOCK_CMD RCC_PB1PeriphClockCmd
#else
#define RTC_DOMAIN_CLOCKS (RCC_APB1Periph_PWR | RCC_APB1Periph_BKP)
#define RTC_DOMAIN_CLOCK_CMD RCC_APB1PeriphClockCmd
#endif

#define RTC_MAGIC   0xA5C3      // BKP_DR1: the RTC was set up by begin()
#define RTC_LSI_HZ  40000

RTCClass Rtc;
static void (*alarmCallback)(void) = nullptr;

bool RTCClass::begin(bool useLSE)
{
  RTC_DOMAIN_CLOCK_CMD(RTC_DOMAIN_CLOCKS, ENABLE);
  PWR_BackupAccessCmd(ENABLE);

  if (BKP_ReadBackupRegister(BKP_DR1) == RTC_MAGIC) {
    _lse = BKP_ReadBackupRegister(BKP_DR2) == 1;
    _wasRunning = true;
    RTC_WaitForSynchro();
    return true;
  }

  _wasRunning = false;
  BKP_DeInit();
  _lse = false;
  if (useLSE) {
    RCC_LSEConfig(RCC_LSE_ON);
    uint32_t t0 = millis();
    while (RCC_GetFlagStatus(RCC_FLAG_LSERDY) == RESET && millis() - t0 < 2000);
    _lse = RCC_GetFlagStatus(RCC_FLAG_LSERDY) == SET;
  }
  if (_lse) {
    RCC_RTCCLKConfig(RCC_RTCCLKSource_LSE);
  } else {
    RCC_LSEConfig(RCC_LSE_OFF);
    RCC_LSICmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_LSIRDY) == RESET);
    RCC_RTCCLKConfig(RCC_RTCCLKSource_LSI);
  }
  RCC_RTCCLKCmd(ENABLE);
  RTC_WaitForLastTask();
  RTC_WaitForSynchro();
  RTC_SetPrescaler(_lse ? 32767 : RTC_LSI_HZ - 1);
  RTC_WaitForLastTask();
  RTC_SetCounter(0);
  RTC_WaitForLastTask();
  BKP_WriteBackupRegister(BKP_DR2, _lse ? 1 : 0);
  BKP_WriteBackupRegister(BKP_DR1, RTC_MAGIC);
  return true;
}

void RTCClass::setEpoch(uint32_t seconds)
{
  RTC_WaitForLastTask();
  RTC_SetCounter(seconds);
  RTC_WaitForLastTask();
}

uint32_t RTCClass::getEpoch(void)
{
  return RTC_GetCounter();
}

void RTCClass::setTime(int year, int month, int day, int hour, int minute, int second)
{
  struct tm t = {};
  t.tm_year = year - 1900;
  t.tm_mon = month - 1;
  t.tm_mday = day;
  t.tm_hour = hour;
  t.tm_min = minute;
  t.tm_sec = second;
  setEpoch((uint32_t)mktime(&t));    // no TZ set: mktime works in UTC
}

void RTCClass::getTime(struct tm *t)
{
  time_t now = getEpoch();
  gmtime_r(&now, t);
}

void RTCClass::setAlarmEpoch(uint32_t seconds, void (*callback)(void))
{
  alarmCallback = callback;
  RTC_WaitForLastTask();
  RTC_SetAlarm(seconds);
  RTC_WaitForLastTask();
  RTC_ClearITPendingBit(RTC_IT_ALR);
  RTC_ITConfig(RTC_IT_ALR, ENABLE);
  RTC_WaitForLastTask();
  NVIC_EnableIRQ(RTC_IRQn);
}

void RTCClass::detachAlarm(void)
{
  RTC_ITConfig(RTC_IT_ALR, DISABLE);
  RTC_WaitForLastTask();
  alarmCallback = nullptr;
}

extern "C" void RTC_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
extern "C" void RTC_IRQHandler(void)
{
  if (RTC_GetITStatus(RTC_IT_ALR) != RESET) {
    RTC_ClearITPendingBit(RTC_IT_ALR);
    RTC_WaitForLastTask();
    if (alarmCallback) {
      alarmCallback();
    }
  }
  RTC_ClearITPendingBit(RTC_IT_SEC | RTC_IT_OW);
  RTC_WaitForLastTask();
}
