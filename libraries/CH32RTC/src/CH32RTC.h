/*
  CH32RTC: the real-time clock of the V10x, V20x, V30x, L10x and V4x7 (a seconds counter in the backup domain).
  It keeps counting through resets, and through power-off when VBAT has a battery.
  Times are seconds since 1970-01-01 (Unix time, UTC); setTime()/getTime() convert to a date.
*/

#ifndef CH32RTC_h
#define CH32RTC_h

#include <Arduino.h>
#include <time.h>

#if !defined(CH32V10x) && !defined(CH32V20x) && !defined(CH32V30x) && !defined(CH32L10x) && !defined(CH32V4x7)
#error "CH32RTC: this chip has no RTC (the V00x, VM00X and X035 have none)"
#endif

class CH32RTC {
  public:
    // Starts the RTC from the 32.768 kHz crystal (LSE), or the LSI (about 40 kHz, +-40 %) if there is
    // no crystal or useLSE is false. If the RTC already runs from an earlier begin(), it keeps its time.
    bool begin(bool useLSE = true);
    bool isLSE(void) { return _lse; }
    bool wasRunning(void) { return _wasRunning; }    // true: the time survived the reset

    void setEpoch(uint32_t seconds);
    uint32_t getEpoch(void);

    void setTime(int year, int month, int day, int hour, int minute, int second);
    void getTime(struct tm *t);                       // tm_year = years since 1900, tm_mon = 0-11

    // calls callback (from the interrupt) when the counter reaches seconds
    void setAlarmEpoch(uint32_t seconds, void (*callback)(void));
    void detachAlarm(void);

  private:
    bool _lse = false;
    bool _wasRunning = false;
};

extern CH32RTC Rtc;

#endif
