/*
 *******************************************************************************
 * Copyright (c) 2017, STMicroelectronics
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 * 3. Neither the name of STMicroelectronics nor the names of its contributors
 *    may be used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *******************************************************************************
 Modified 22 July 2023 by TempersLee
 Modified 13 November 2026 by medtty (for the CH32V4x7)
 Modified 7 December 2026 by medtty (USART remaps)
 Modified 14 December 2026 by medtty (TIM1-4 remaps)
 */

#ifndef _PINAF_CH32V4X7_H_
#define _PINAF_CH32V4X7_H_

#include <stdint.h>
#include "PinNames.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Remap selectors used in PeripheralPins.c (CH_PIN_DATA AFNUM field).
 * AFIO_NONE leaves the reset (default) mapping untouched.
 */
enum {
  AFIO_NONE,
  AFIO_Remap_I2C1_ENABLE,     /* I2C1 SCL/SDA -> PB8/PB9 */
  AFIO_Remap_I2C1_DISABLE,    /* I2C1 SCL/SDA -> PB6/PB7 */
  AFIO_Remap_SPI3_ENABLE,     /* SPI3 -> PA4/PC10/PC11/PC12 */
  AFIO_Remap_SPI3_DISABLE,    /* SPI3 -> PA15/PB3/PB4/PB5 */
  AFIO_Remap_USART1_PB6,              /* USART1 TX/RX -> PB6/PB7 */
  AFIO_Remap_USART1_PB15,             /* USART1 TX/RX -> PB15/PA8 */
  AFIO_Remap_USART2_PD5,              /* USART2 TX/RX -> PD5/PD6 */
  AFIO_Remap_USART3_PD8,              /* USART3 TX/RX -> PD8/PD9 */
  AFIO_Remap_USART4_PB0,              /* USART4 TX/RX -> PB0/PB1 */
  AFIO_Remap_USART5_PB4,              /* USART5 TX/RX -> PB4/PB5 */
  AFIO_Remap_USART5_PE8,              /* USART5 TX/RX -> PE8/PE9 */
  AFIO_Remap_USART6_PB8,              /* USART6 TX/RX -> PB8/PB9 */
  AFIO_Remap_USART6_PE10,             /* USART6 TX/RX -> PE10/PE11 */
  AFIO_Remap_USART9_PA4,              /* USART9 TX/RX -> PA4/PA5 */
  AFIO_Remap_USART9_PE3,              /* USART9 TX/RX -> PE3/PE4 */
  AFIO_Remap_USART10_PD11,            /* USART10 TX/RX -> PD11/PD12 */
  AFIO_Remap_TIM1_DISABLE,            /* TIM1 CH1-4 -> PA8-PA11, CH1N-3N -> PB13-PB15 */
  AFIO_FullRemap_TIM1_ENABLE,         /* TIM1 CH1/CH2 -> PE9/PE11, CH1N-3N -> PE8/PE10/PE12 */
  AFIO_Remap_TIM2_DISABLE,            /* TIM2 CH1-4 -> PA0-PA3 */
  AFIO_FullRemap_TIM2_ENABLE,         /* TIM2 CH1-4 -> PA15/PB3/PB10/PB11 */
  AFIO_Remap_TIM3_DISABLE,            /* TIM3 CH1-4 -> PA6/PA7/PB0/PB1 */
  AFIO_PartialRemap_TIM3_ENABLE,      /* TIM3 CH1/CH2 -> PB4/PB5 */
  AFIO_Remap_TIM4_DISABLE,            /* TIM4 CH1-4 -> PB6-PB9 */
  AFIO_Remap_TIM4_ENABLE,             /* TIM4 CH1-4 -> PD12-PD15 */
};

static inline void pinV32_DisconnectDebug(PinName pin)
{
  (void)pin;  /* Keep the SDI programming pins (PA13/PA14) connected. */
}

static inline void pin_SetV32AFPin(uint32_t afnum)
{
  // Enable AFIO clock
  RCC_APB2PeriphClockCmd(RCC_APB2Periph_AFIO, ENABLE);

  switch (afnum) {
    case AFIO_Remap_I2C1_ENABLE:
      GPIO_PinRemapConfig(GPIO_Remap_I2C1, ENABLE);
      break;
    case AFIO_Remap_I2C1_DISABLE:
      GPIO_PinRemapConfig(GPIO_Remap_I2C1, DISABLE);
      break;
    case AFIO_Remap_SPI3_ENABLE:
      GPIO_PinRemapConfig(GPIO_Remap_SPI3, ENABLE);
      break;
    case AFIO_Remap_SPI3_DISABLE:
      GPIO_PinRemapConfig(GPIO_Remap_SPI3, DISABLE);
      break;
    case AFIO_Remap_USART1_PB6:
      GPIO_PinRemapConfig(GPIO_PartialRemap1_USART1, ENABLE);
      break;
    case AFIO_Remap_USART1_PB15:
      GPIO_PinRemapConfig(GPIO_PartialRemap2_USART1, ENABLE);
      break;
    case AFIO_Remap_USART2_PD5:
      GPIO_PinRemapConfig(GPIO_Remap_USART2, ENABLE);
      break;
    case AFIO_Remap_USART3_PD8:
      GPIO_PinRemapConfig(GPIO_FullRemap_USART3, ENABLE);
      break;
    case AFIO_Remap_USART4_PB0:
      GPIO_PinRemapConfig(GPIO_PartialRemap_USART4, ENABLE);
      break;
    case AFIO_Remap_USART5_PB4:
      GPIO_PinRemapConfig(GPIO_PartialRemap_USART5, ENABLE);
      break;
    case AFIO_Remap_USART5_PE8:
      GPIO_PinRemapConfig(GPIO_FullRemap_USART5, ENABLE);
      break;
    case AFIO_Remap_USART6_PB8:
      GPIO_PinRemapConfig(GPIO_PartialRemap_USART6, ENABLE);
      break;
    case AFIO_Remap_USART6_PE10:
      GPIO_PinRemapConfig(GPIO_FullRemap_USART6, ENABLE);
      break;
    case AFIO_Remap_USART9_PA4:
      GPIO_PinRemapConfig(GPIO_PartialRemap_USART9, ENABLE);
      break;
    case AFIO_Remap_USART9_PE3:
      GPIO_PinRemapConfig(GPIO_FullRemap_USART9, ENABLE);
      break;
    case AFIO_Remap_USART10_PD11:
      GPIO_PinRemapConfig(GPIO_FullRemap_USART10, ENABLE);
      break;
    case AFIO_Remap_TIM1_DISABLE:
      GPIO_PinRemapConfig(GPIO_FullRemap_TIM1, DISABLE);
      break;
    case AFIO_FullRemap_TIM1_ENABLE:
      GPIO_PinRemapConfig(GPIO_FullRemap_TIM1, ENABLE);
      break;
    case AFIO_Remap_TIM2_DISABLE:
      GPIO_PinRemapConfig(GPIO_FullRemap_TIM2, DISABLE);
      break;
    case AFIO_FullRemap_TIM2_ENABLE:
      GPIO_PinRemapConfig(GPIO_FullRemap_TIM2, ENABLE);
      break;
    case AFIO_Remap_TIM3_DISABLE:
      GPIO_PinRemapConfig(GPIO_FullRemap_TIM3, DISABLE);
      break;
    case AFIO_PartialRemap_TIM3_ENABLE:
      GPIO_PinRemapConfig(GPIO_PartialRemap_TIM3, ENABLE);
      break;
    case AFIO_Remap_TIM4_DISABLE:
      GPIO_PinRemapConfig(GPIO_Remap_TIM4, DISABLE);
      break;
    case AFIO_Remap_TIM4_ENABLE:
      GPIO_PinRemapConfig(GPIO_Remap_TIM4, ENABLE);
      break;
    default:
    case AFIO_NONE:
      break;
  }
}

#ifdef __cplusplus
}
#endif

#endif