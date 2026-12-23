/*
  SoftwareSerial for CH32: see SoftwareSerial.h.
  Created 21 December 2026 by medtty
*/

#include "SoftwareSerial.h"
#include <stddef.h>

SoftwareSerial *SoftwareSerial::active = nullptr;

// Low word of the SysTick counter. It counts up and starts again from 0 every millisecond
// (on the V10x the SysTick interrupt sets it back to 0).
static inline uint32_t ticksNow()
{
#if defined(CH32V10x)
  return *(volatile uint32_t *)0xE000F004;
#else
  return *(volatile uint32_t *)((uintptr_t)SysTick + offsetof(SysTick_Type, CNT));
#endif
}

static inline uint32_t ticksPerMs()
{
#if defined(CH32V10x)
  return *(volatile uint32_t *)0xE000F00C + 1;
#else
  return *(volatile uint32_t *)((uintptr_t)SysTick + offsetof(SysTick_Type, CMP)) + 1;
#endif
}

// Counts SysTick ticks from a start point across the millisecond restarts.
struct TickClock {
  uint32_t last, elapsed, tms;
  void start() { tms = ticksPerMs(); last = ticksNow(); elapsed = 0; }
  void waitUntil(uint32_t t)
  {
    while (elapsed < t) {
      uint32_t now = ticksNow();
      if (now >= last) {
        elapsed += now - last;
      } else {
        elapsed += (last < tms) ? now + tms - last : now;  // V10x: runs past tms with interrupts off
      }
      last = now;
    }
  }
};

SoftwareSerial::SoftwareSerial(uint32_t receivePin, uint32_t transmitPin, bool inverseLogic)
  : _rxPin(receivePin), _txPin(transmitPin), _inverse(inverseLogic)
{
}

SoftwareSerial::~SoftwareSerial()
{
  end();
}

void SoftwareSerial::begin(long speed)
{
  uint32_t hz = SystemCoreClock;
#if defined(CH32V10x)
  hz /= 8;  // SysTick runs at HCLK/8 there
#endif
  _bitTicks = (hz + (uint32_t)speed / 2) / (uint32_t)speed;

  PinName tx = digitalPinToPinName(_txPin);
  _txPort = get_GPIO_Port(CH_PORT(tx));
  _txMask = CH_GPIO_PIN(tx);
  digitalWrite(_txPin, _inverse ? LOW : HIGH);  // idle
  pinMode(_txPin, OUTPUT);

  PinName rx = digitalPinToPinName(_rxPin);
  _rxPort = get_GPIO_Port(CH_PORT(rx));
  _rxMask = CH_GPIO_PIN(rx);
  pinMode(_rxPin, _inverse ? INPUT_PULLDOWN : INPUT_PULLUP);
  listen();
}

void SoftwareSerial::end()
{
  stopListening();
}

bool SoftwareSerial::listen()
{
  if (active == this || _bitTicks == 0) {
    return false;
  }
  if (active) {
    active->stopListening();
  }
  _head = _tail = 0;
  _overflow = false;
  active = this;
  attachInterrupt(_rxPin, handleInterrupt, _inverse ? RISING : FALLING);
  return true;
}

bool SoftwareSerial::stopListening()
{
  if (active != this) {
    return false;
  }
  detachInterrupt(_rxPin);
  active = nullptr;
  return true;
}

void SoftwareSerial::handleInterrupt()
{
  if (active) {
    active->recv();
  }
}

// Runs in the pin interrupt, from the start bit's edge: reads the 8 data bits in the
// middle of each bit and waits for the stop bit.
void SoftwareSerial::recv()
{
  // The edges inside a byte leave the interrupt pending, so it comes once more after the byte:
  // only read if the line really is at a start bit
  if (((_rxPort->INDR & _rxMask) != 0) != _inverse) {
    return;
  }
  TickClock clk;
  clk.start();
  uint32_t t = _bitTicks + _bitTicks / 2;  // middle of data bit 0
  uint8_t d = 0;
  for (uint8_t i = 0; i < 8; i++) {
    clk.waitUntil(t);
    bool high = (_rxPort->INDR & _rxMask) != 0;
    if (high != _inverse) {
      d |= (uint8_t)(1 << i);
    }
    t += _bitTicks;
  }
  clk.waitUntil(t);  // middle of the stop bit

  uint8_t next = (uint8_t)((_tail + 1) % SOFTSERIAL_RX_BUFFER);
  if (next != _head) {
    _buf[_tail] = d;
    _tail = next;
  } else {
    _overflow = true;
  }
  // the data bits' edges set the pin's EXTI flag again: clear it
  EXTI->INTFR = 1UL << CH_PIN(digitalPinToPinName(_rxPin));
}

size_t SoftwareSerial::write(uint8_t b)
{
  if (_bitTicks == 0) {
    return 0;
  }
  volatile uint32_t *one = _inverse ? &_txPort->BCR : &_txPort->BSHR;   // line high (mark)
  volatile uint32_t *zero = _inverse ? &_txPort->BSHR : &_txPort->BCR;  // line low (space)
  uint32_t mask = _txMask;
  uint16_t frame = (uint16_t)((uint16_t)b << 1);  // start bit 0, then 8 data bits

  TickClock clk;
  __disable_irq();
  clk.start();
  uint32_t t = 0;
  for (uint8_t i = 0; i < 9; i++) {
    *((frame & 1) ? one : zero) = mask;
    frame >>= 1;
    t += _bitTicks;
    clk.waitUntil(t);
  }
  *one = mask;
  // the stop bit may last longer, so other interrupts (a UART's receive) get their turn here
  __enable_irq();
  clk.waitUntil(t + _bitTicks);
  return 1;
}

int SoftwareSerial::available()
{
  if (active != this) {
    return 0;
  }
  return (_tail + SOFTSERIAL_RX_BUFFER - _head) % SOFTSERIAL_RX_BUFFER;
}

int SoftwareSerial::read()
{
  if (active != this || _head == _tail) {
    return -1;
  }
  uint8_t d = _buf[_head];
  _head = (uint8_t)((_head + 1) % SOFTSERIAL_RX_BUFFER);
  return d;
}

int SoftwareSerial::peek()
{
  if (active != this || _head == _tail) {
    return -1;
  }
  return _buf[_head];
}
