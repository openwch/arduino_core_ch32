/**
 *******************************************************************************
 * @file    user_btn_reset.c
 * @brief   RESET key of a board without an NRST pin.
 *
 * A variant enables it with #define USER_BTN_RESET: USER_BTN names the key
 * (a digital pin number, pressed level USER_BTN_PRESSED_LEVEL). A tap restarts
 * the sketch; a hold of USER_BTN_HOLD_MS resets while the key is still down.
 * A sketch that wants the key for itself turns it off with -DNO_USER_BTN_RESET
 * (e.g. from a boards.txt menu), or by making the pin an output.
 *******************************************************************************
 */

#include "Arduino.h"
#include "core_riscv_ch32yyxx.h"

#if defined(USER_BTN_RESET) && !defined(NO_USER_BTN_RESET)

#ifndef USER_BTN_HOLD_MS
  #define USER_BTN_HOLD_MS       2000
#endif
#ifndef USER_BTN_PRESSED_LEVEL
  #define USER_BTN_PRESSED_LEVEL LOW
#endif
/* the raw level must stay this long before it counts (the contacts bounce) */
#define USER_BTN_DEBOUNCE_MS     20

#if (USER_BTN & PNUM_MASK) >= NUM_DIGITAL_PINS
#error "USER_BTN_RESET: USER_BTN must be a digital pin number"
#endif

static GPIO_TypeDef *btn_port;
static uint32_t btn_index;       /* pin number in the port, 0.. */
static uint32_t btn_pin;         /* pin mask in the port */
static uint8_t  btn_stable;      /* debounced state: 1 = pressed */
static uint8_t  btn_count;       /* ms the raw level has differed from btn_stable */
static uint32_t btn_press_tick;  /* GetTick() when the press was confirmed */

static inline uint32_t btn_raw_pressed(void)
{
  return GPIO_ReadInputDataBit(btn_port, btn_pin) == USER_BTN_PRESSED_LEVEL;
}

/* true while MODE[1:0] of the pin is 00 (input), i.e. the key still works:
   the sketch may have taken the pin over as an output */
static inline uint32_t btn_is_input(void)
{
#if defined(CH32X035)
  __IO uint32_t const *cfg = (btn_index < 8) ? &btn_port->CFGLR :
                             (btn_index < 16) ? &btn_port->CFGHR : &btn_port->CFGXR;
#else
  __IO uint32_t const *cfg = (btn_index < 8) ? &btn_port->CFGLR : &btn_port->CFGHR;
#endif
  return (((*cfg >> ((btn_index & 7) * 4)) & 0x3) == 0);
}

void user_btn_reset_init(void)
{
  PinName const pn = digitalPinToPinName(USER_BTN);

  btn_port = set_GPIO_Port_Clock(CH_PORT(pn));
  btn_index = CH_PIN(pn);
  btn_pin = CH_GPIO_PIN(pn);
  pinMode(USER_BTN, (USER_BTN_PRESSED_LEVEL == LOW) ? INPUT_PULLUP : INPUT_PULLDOWN);

  /* a key that is down while the app starts is not a new press */
  btn_stable = btn_raw_pressed();
  btn_press_tick = (uint32_t)GetTick();
}

/* Called from SysTick_Handler() every millisecond (clock.c) */
void osSystickHandler(void)
{
  if (!btn_is_input()) {
    return;
  }

  uint32_t const raw = btn_raw_pressed();

  if (raw != btn_stable) {
    if (++btn_count < USER_BTN_DEBOUNCE_MS) {
      return;
    }
    btn_count = 0;
    btn_stable = raw;
    if (!raw) {
      /* A tap resets on the release, never on the press: a bootloader that
         samples its key when it starts (TinyUF2 on a board without NRST)
         takes a reset with the key down as a request to stay in DFU mode.
         With the key up it restarts the sketch. */
      NVIC_SystemReset();
    }
    btn_press_tick = (uint32_t)GetTick();
  } else {
    btn_count = 0;
  }

  /* Still down after the hold time: reset with the key down. Such a
     bootloader then stays in DFU mode - the way to reach it on a board
     that has no NRST to double-tap. */
  if (btn_stable && ((uint32_t)GetTick() - btn_press_tick >= USER_BTN_HOLD_MS)) {
    NVIC_SystemReset();
  }
}

#endif /* USER_BTN_RESET && !NO_USER_BTN_RESET */
