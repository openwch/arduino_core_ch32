/*
  Copyright (c) 2011-2012 Arduino.  All right reserved.

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
  See the GNU Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

/*
  Modified 21 December 2026 by medtty (attachInterrupt(pin, isr, mode))
*/

#include "WInterrupts.h"
#include "Arduino.h"
#include "PinAF_ch32yyxx.h"

#include "interrupt.h"


#if !defined(EXTI_MODULE_DISABLED)

void attachInterrupt(uint32_t pin, GPIOMode_TypeDef io_mode,  void (*callback)(void), EXTIMode_TypeDef it_mode, EXTITrigger_TypeDef trigger_mode)
{
  PinName p = digitalPinToPinName(pin);
  GPIO_TypeDef* port = set_GPIO_Port_Clock(CH_PORT(p));
  if (!port) return ;
  pinV32_DisconnectDebug(p);

  ch32_interrupt_enable(port, io_mode, CH_GPIO_PIN(p), callback, it_mode, trigger_mode);
}


// Input mode the pin has now. CFGLR/CFGHR (and CFGXR on the X035) hold 4 bits per pin:
// MODE[1:0] and CNF[3:2]. Input with pull is MODE=00 CNF=10; OUTDR then picks up (1) or down (0).
static GPIOMode_TypeDef currentInputMode(GPIO_TypeDef *port, uint32_t pin)
{
  uint32_t cfg;
  if (pin < 8) {
    cfg = port->CFGLR >> (pin * 4);
#if !defined(CH32VM00X)
  } else if (pin < 16) {
    cfg = port->CFGHR >> ((pin - 8) * 4);
#endif
#if defined(CH32X035)
  } else if (pin < 24) {
    cfg = port->CFGXR >> ((pin - 16) * 4);
#endif
  } else {
    return GPIO_Mode_IN_FLOATING;
  }
  if ((cfg & 0xF) == 0x8) {
    return (port->OUTDR & (1UL << pin)) ? GPIO_Mode_IPU : GPIO_Mode_IPD;
  }
  return GPIO_Mode_IN_FLOATING;
}

void attachInterrupt(uint32_t pin, void (*callback)(void), uint32_t mode)
{
  EXTITrigger_TypeDef trigger;
  switch (mode) {
    case RISING:
    case HIGH:
      trigger = EXTI_Trigger_Rising;
      break;
    case CHANGE:
      trigger = EXTI_Trigger_Rising_Falling;
      break;
    default:  // FALLING, LOW
      trigger = EXTI_Trigger_Falling;
      break;
  }
  PinName p = digitalPinToPinName(pin);
  GPIO_TypeDef *port = set_GPIO_Port_Clock(CH_PORT(p));
  if (!port) return;
  attachInterrupt(pin, currentInputMode(port, CH_PIN(p)), callback, EXTI_Mode_Interrupt, trigger);
}

void detachInterrupt(uint32_t pin)
{
  PinName p = digitalPinToPinName(pin);
  GPIO_TypeDef* port = get_GPIO_Port(CH_PORT(p));
  if (!port)
	  return;
  ch32_interrupt_disable(port, CH_GPIO_PIN(p));
}

#endif