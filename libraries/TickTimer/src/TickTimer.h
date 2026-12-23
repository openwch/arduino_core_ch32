/*
  TickTimer: runs a function every N milliseconds, or once after N milliseconds.

  The timers count on the core's 1 ms SysTick interrupt, so no TIMx is used up and any number
  of them can run. The function is called inside the SysTick interrupt: keep it short (set a
  flag, toggle a pin). Start and stop timers from the sketch or from a timer function, not
  from other interrupts. Uses the core's osSystickHandler() hook.

  Created 23 December 2026 by medtty
*/

#ifndef TickTimer_h
#define TickTimer_h

#include <Arduino.h>

class TickTimer {
  public:
    typedef void (*Function)(void);
    typedef void (*FunctionArg)(void *arg);

    ~TickTimer() { stop(); }

    void every(uint32_t ms, Function fn);                    // again and again
    void every(uint32_t ms, FunctionArg fn, void *arg);
    void after(uint32_t ms, Function fn);                    // once
    void after(uint32_t ms, FunctionArg fn, void *arg);
    void stop(void);
    bool running(void) { return _running; }

    static void tick(void);  // every 1 ms, from SysTick (internal)

  private:
    void start(uint32_t ms, bool repeat, Function fn, FunctionArg fnArg, void *arg);
    void unlink(void);

    Function _fn = nullptr;
    FunctionArg _fnArg = nullptr;
    void *_arg = nullptr;
    uint32_t _period = 0;             // 0: once
    volatile uint32_t _left = 0;
    volatile bool _running = false;
    volatile bool _due = false;
    TickTimer *_next = nullptr;

    static TickTimer *_first;
};

#endif
