/********************************** (C) COPYRIGHT *******************************
* File Name          : main.c
* Author             : WCH
* Version            : V1.0.0
* Date               : 2026/01/19
* Description        : Main program body.
*********************************************************************************
* Copyright (c) 2021 Nanjing Qinheng Microelectronics Co., Ltd.
* Attention: This software (modified or not) and binary are used for
* microcontroller manufactured by Nanjing Qinheng Microelectronics.
*******************************************************************************/

/*
  OPA: the V4x7's built-in operational amplifier.
  Pins: + input PB12 or PA6, - input PB13 or PA5, output PB1 or PA7.

  begin(plus, minus, out): op-amp with your own feedback (wire out to minus for a voltage follower).
  beginPGA(plus, out, gain): amplifier with the internal resistors, gain 4, 8, 16 or 32;
  the minus pin is not used.

  Based on the OPA example of the CH32V407 EVT (header above).
  Created 21 December 2026 by medtty
*/

#ifndef OPA_h
#define OPA_h

#include <Arduino.h>

#if !defined(CH32V4x7)
#error "OPA: this library is for the CH32V4x7"
#endif

class OPAClass {
  public:
    bool begin(uint32_t plusPin, uint32_t minusPin, uint32_t outPin, bool highSpeed = false);
    bool beginPGA(uint32_t plusPin, uint32_t outPin, uint8_t gain, bool highSpeed = false);
    void end();
};

extern OPAClass OPA_1;

#endif
