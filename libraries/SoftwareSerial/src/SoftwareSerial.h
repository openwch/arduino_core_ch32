/*
  SoftwareSerial: a serial port on any two pins, in software. 8 data bits, no parity,
  1 stop bit.

  Receiving: the start bit's falling edge starts a pin interrupt, which reads the rest of the
  byte (the CPU is busy for that byte). Sending: the start and data bits are timed with
  interrupts off, the stop bit with interrupts on. Do not send from an interrupt.
  Bit times come from the SysTick counter. Only one port receives at a time: listen().
  Below 9600 baud a byte takes longer than 1 ms and millis() falls behind.

  Created 21 December 2026 by medtty
*/

#ifndef SoftwareSerial_h
#define SoftwareSerial_h

#include <Arduino.h>

#ifndef SOFTSERIAL_RX_BUFFER
#define SOFTSERIAL_RX_BUFFER 64  // receive buffer size, bytes
#endif

class SoftwareSerial : public Stream {
  public:
    SoftwareSerial(uint32_t receivePin, uint32_t transmitPin, bool inverseLogic = false);
    ~SoftwareSerial();
    void begin(long speed);
    void end();
    bool listen();                 // make this port the one that receives; true if it changed
    bool isListening() { return active == this; }
    bool stopListening();
    bool overflow() { bool r = _overflow; _overflow = false; return r; }
    int peek();

    virtual size_t write(uint8_t byte);
    virtual int read();
    virtual int available();
    virtual void flush() {}
    operator bool() { return true; }

    using Print::write;

    static void handleInterrupt();  // the receive pin's interrupt (internal)

  private:
    void recv();

    uint32_t _rxPin, _txPin;
    GPIO_TypeDef *_rxPort = nullptr, *_txPort = nullptr;
    uint32_t _rxMask = 0, _txMask = 0;
    bool _inverse;
    bool _overflow = false;
    uint32_t _bitTicks = 0;        // SysTick ticks per bit
    uint8_t _buf[SOFTSERIAL_RX_BUFFER];
    volatile uint8_t _head = 0, _tail = 0;

    static SoftwareSerial *active;
};

#endif
