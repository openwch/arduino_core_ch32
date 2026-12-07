#include "IWatchdog.h"

IWatchdogClass IWatchdog;

void IWatchdogClass::begin(uint32_t timeout, uint32_t window)
{
  set(timeout, window);
  IWDG_ReloadCounter();
  IWDG_Enable();
  _enabled = true;
}

void IWatchdogClass::set(uint32_t timeout, uint32_t window)
{
  (void)window;
  if (timeout < IWDG_TIMEOUT_MIN) {
    timeout = IWDG_TIMEOUT_MIN;
  } else if (timeout > IWDG_TIMEOUT_MAX) {
    timeout = IWDG_TIMEOUT_MAX;
  }

  // LSI ticks in the timeout, then the smallest prescaler (4, 8, ... 256) that fits 12 bits
  uint64_t ticks = ((uint64_t)timeout * IWDG_LSI_HZ) / 1000000ULL;
  uint8_t code = 0;
  uint32_t div = 4;
  while (ticks / div > 4096 && code < 6) {
    code++;
    div <<= 1;
  }
  uint32_t reload = ticks / div;
  if (reload == 0) {
    reload = 1;
  }

  // a running watchdog takes new values only after the last update is done
  while (IWDG_GetFlagStatus(IWDG_FLAG_PVU) == SET || IWDG_GetFlagStatus(IWDG_FLAG_RVU) == SET);
  IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
  IWDG_SetPrescaler(code);
  IWDG_SetReload(reload - 1);
  _timeout = timeout;
  if (_enabled) {
    IWDG_ReloadCounter();
  }
}

void IWatchdogClass::get(uint32_t *timeout, uint32_t *window)
{
  if (timeout) {
    *timeout = _timeout;
  }
  if (window) {
    *window = _timeout;
  }
}

void IWatchdogClass::reload(void)
{
  IWDG_ReloadCounter();
}

bool IWatchdogClass::isReset(bool clear)
{
  bool r = RCC_GetFlagStatus(RCC_FLAG_IWDGRST) == SET;
  if (clear) {
    clearReset();
  }
  return r;
}

void IWatchdogClass::clearReset(void)
{
  RCC_ClearFlag();    // clears every reset flag, as on the STM32
}
