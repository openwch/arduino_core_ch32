/*
  TickTimer: see TickTimer.h.
  Created 23 December 2026 by medtty
*/

#include "TickTimer.h"

#if defined(CH32V4x7)
#define SysTicK_IRQn SysTick_IRQn
#endif

TickTimer *TickTimer::_first = nullptr;

// Only the SysTick interrupt walks the list: hold that one off, not all of them.
// The fences keep the compiler and the CPU from moving list changes out of the held-off part.
static inline void holdTick(void)
{
  NVIC_DisableIRQ(SysTicK_IRQn);
  __asm volatile ("fence" : : : "memory");
}

static inline void releaseTick(void)
{
  __asm volatile ("fence" : : : "memory");
  NVIC_EnableIRQ(SysTicK_IRQn);
}

// the core's SysTick_Handler calls this every millisecond
extern "C" void osSystickHandler(void)
{
  TickTimer::tick();
}

void TickTimer::unlink(void)
{
  for (TickTimer **p = &_first; *p; p = &(*p)->_next) {
    if (*p == this) {
      *p = _next;
      break;
    }
  }
  _next = nullptr;
  _running = false;
  _due = false;
}

void TickTimer::start(uint32_t ms, bool repeat, Function fn, FunctionArg fnArg, void *arg)
{
  stop();
  if (fn == nullptr && fnArg == nullptr) {
    return;
  }
  if (ms == 0) {
    ms = 1;
  }
  _fn = fn;
  _fnArg = fnArg;
  _arg = arg;
  _period = repeat ? ms : 0;
  _left = ms;
  holdTick();
  _next = _first;
  _first = this;
  _running = true;
  releaseTick();
}

void TickTimer::stop(void)
{
  if (!_running) {
    return;
  }
  holdTick();
  unlink();
  releaseTick();
}

void TickTimer::every(uint32_t ms, Function fn)
{
  start(ms, true, fn, nullptr, nullptr);
}

void TickTimer::every(uint32_t ms, FunctionArg fn, void *arg)
{
  start(ms, true, nullptr, fn, arg);
}

void TickTimer::after(uint32_t ms, Function fn)
{
  start(ms, false, fn, nullptr, nullptr);
}

void TickTimer::after(uint32_t ms, FunctionArg fn, void *arg)
{
  start(ms, false, nullptr, fn, arg);
}

void TickTimer::tick(void)
{
  bool any = false;
  for (TickTimer *t = _first; t; t = t->_next) {
    if (--t->_left == 0) {
      t->_left = t->_period;
      t->_due = true;
      any = true;
    }
  }
  // a function may start or stop any timer, so look from the start again after each call
  while (any) {
    TickTimer *t = _first;
    while (t && !t->_due) {
      t = t->_next;
    }
    if (t == nullptr) {
      break;
    }
    Function fn = t->_fn;
    FunctionArg fnArg = t->_fnArg;
    void *arg = t->_arg;
    t->_due = false;
    if (t->_period == 0) {
      t->unlink();
    }
    if (fnArg) {
      fnArg(arg);
    } else {
      fn();
    }
  }
}
