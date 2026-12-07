/*
  Servo.h - Interrupt driven Servo library for Arduino using 16 bit timers- Version 2
  Copyright (c) 2009 Michael Margolis.  All right reserved.

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
  Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

/*
  Servo library for CH32: drives up to 12 servos on any pins with one timer (TIMER_SERVO in the variant).
  Same API as the Arduino Servo library. Based on the STM32duino Servo library (LGPL 2.1).
  Modified 1 December 2026 by medtty: ported to CH32 (#139)
*/

#ifndef Servo_h
#define Servo_h

#include <Arduino.h>

#define Servo_VERSION           2

#define MIN_PULSE_WIDTH         544     // shortest pulse sent to a servo (us)
#define MAX_PULSE_WIDTH         2400    // longest pulse sent to a servo (us)
#define DEFAULT_PULSE_WIDTH     1500    // pulse after attach() (us)
#define REFRESH_INTERVAL        20000   // time between pulses to one servo (us)

#define SERVOS_PER_TIMER        12
#define MAX_SERVOS              SERVOS_PER_TIMER

#define INVALID_SERVO           255

typedef struct {
  uint8_t nbr;
  uint8_t isActive;
} ServoPin_t;

typedef struct {
  ServoPin_t Pin;
  volatile unsigned int ticks;    // pulse width in us
} servo_t;

class Servo {
  public:
    Servo();
    uint8_t attach(int pin);                     // attach to a pin, returns the channel or INVALID_SERVO
    uint8_t attach(int pin, int min, int max);   // same, with the pulse range in us
    void detach();
    void write(int value);                       // angle 0-180, or a pulse width in us if 544 or more
    void writeMicroseconds(int value);
    int read();                                  // angle 0-180
    int readMicroseconds();
    bool attached();
  private:
    uint8_t servoIndex;
    int16_t min;    // MIN_PULSE_WIDTH - min, in steps of 4 us
    int16_t max;    // MAX_PULSE_WIDTH - max, in steps of 4 us
};

#endif
