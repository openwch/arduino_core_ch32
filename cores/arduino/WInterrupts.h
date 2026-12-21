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

#ifndef _WIRING_INTERRUPTS_
#define _WIRING_INTERRUPTS_

#include <stdint.h>
#include "interrupt.h"



void attachInterrupt(uint32_t pin,GPIOMode_TypeDef io_mode, void (*callback)(void), EXTIMode_TypeDef it_mode, EXTITrigger_TypeDef trigger_mode);
void detachInterrupt(uint32_t pin);

// Short form: mode is RISING, FALLING or CHANGE (LOW/HIGH work as FALLING/RISING,
// EXTI only detects edges). The pin keeps the pull-up/pull-down set by pinMode().
void attachInterrupt(uint32_t pin, void (*callback)(void), uint32_t mode);

#endif /* _WIRING_INTERRUPTS_ */
