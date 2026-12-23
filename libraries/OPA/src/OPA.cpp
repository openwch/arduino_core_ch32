/*
  OPA library for the V4x7: see OPA.h.
  Created 21 December 2026 by medtty
*/

#include "OPA.h"

OPAClass OPA_1;

static void analogPin(uint32_t pin)
{
  PinName p = digitalPinToPinName(pin);
  GPIO_InitTypeDef g = {};
  g.GPIO_Pin = CH_GPIO_PIN(p);
  g.GPIO_Mode = GPIO_Mode_AIN;
  GPIO_Init(set_GPIO_Port_Clock(CH_PORT(p)), &g);
}

// channel numbers as in the EVT example: + PB12/PA6, - PB13/PA5, out PB1/PA7
static int plusChannel(uint32_t pin)
{
  PinName p = digitalPinToPinName(pin);
  return p == PB_12 ? CHP0 : p == PA_6 ? CHP1 : -1;
}

static int minusChannel(uint32_t pin)
{
  PinName p = digitalPinToPinName(pin);
  return p == PB_13 ? CHN0 : p == PA_5 ? CHN1 : -1;
}

static int outChannel(uint32_t pin)
{
  PinName p = digitalPinToPinName(pin);
  return p == PB_1 ? OUT_IO_OUT0 : p == PA_7 ? OUT_IO_OUT1 : -1;
}

static bool start(int plus, int minus, int out, bool fb, bool hs, uint32_t plusPin, uint32_t minusPin, uint32_t outPin)
{
  if (plus < 0 || minus < 0 || out < 0) {
    return false;
  }
  analogPin(plusPin);
  if (minusPin != (uint32_t)-1) {
    analogPin(minusPin);
  }
  analogPin(outPin);
  OPA_InitTypeDef o = {};
  o.PSEL = (OPA_PSEL_TypeDef)plus;
  o.NSEL = (OPA_NSEL_TypeDef)minus;
  o.Mode = (OPA_Mode_TypeDef)out;
  o.FB = fb ? FB_ON : FB_OFF;
  o.HS = hs ? HS_ON : HS_OFF;
  o.PGADIF = PGADIF_GND;
  OPA_DeInit();  // OPA_Init() does not clear an earlier high-speed setting
  OPA_Init(&o);
  OPA_Cmd(ENABLE);
  return true;
}

bool OPAClass::begin(uint32_t plusPin, uint32_t minusPin, uint32_t outPin, bool highSpeed)
{
  return start(plusChannel(plusPin), minusChannel(minusPin), outChannel(outPin), false, highSpeed,
               plusPin, minusPin, outPin);
}

bool OPAClass::beginPGA(uint32_t plusPin, uint32_t outPin, uint8_t gain, bool highSpeed)
{
  int n = gain == 4 ? CHN_PGA_4xIN : gain == 8 ? CHN_PGA_8xIN : gain == 16 ? CHN_PGA_16xIN :
          gain == 32 ? CHN_PGA_32xIN : -1;
  return start(plusChannel(plusPin), n, outChannel(outPin), true, highSpeed, plusPin, (uint32_t)-1, outPin);
}

void OPAClass::end()
{
  OPA_Cmd(DISABLE);
}
