/*
  Copyright (c) 2017 Arduino LLC. All right reserved.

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
  Servo library for CH32, based on the STM32duino Servo library (LGPL 2.1).

  TIMER_SERVO counts in microseconds. Each overflow ends the pulse of one servo and starts the next one;
  after the last servo the timer waits for the rest of the 20 ms frame.

  Modified 1 December 2026 by medtty: ported to CH32 (#139)
*/

#include <Arduino.h>
#include <Servo.h>

#if !defined(TIMER_SERVO)
#error "This variant has no TIMER_SERVO"
#endif

#define usToTicks(_us)    (_us)     // the timer ticks once per microsecond
#define ticksToUs(_ticks) (_ticks)

#define SERVO_MIN() (MIN_PULSE_WIDTH - this->min * 4)
#define SERVO_MAX() (MAX_PULSE_WIDTH - this->max * 4)

static servo_t servos[MAX_SERVOS];
static volatile int8_t timerChannel = -1;     // servo whose pulse is running, -1 = rest of the frame
static uint8_t ServoCount = 0;
static uint32_t CumulativeCountSinceRefresh = 0;
static HardwareTimer TimerServo(TIMER_SERVO);

static void Servo_PeriodElapsedCallback()
{
  if (timerChannel < 0) {
    CumulativeCountSinceRefresh = 0;
  } else if (timerChannel < ServoCount && servos[timerChannel].Pin.isActive) {
    digitalWrite(servos[timerChannel].Pin.nbr, LOW);
  }

  timerChannel++;
  if (timerChannel < ServoCount && timerChannel < SERVOS_PER_TIMER) {
    TimerServo.setOverflow(servos[timerChannel].ticks);
    CumulativeCountSinceRefresh += servos[timerChannel].ticks;
    if (servos[timerChannel].Pin.isActive) {
      digitalWrite(servos[timerChannel].Pin.nbr, HIGH);
    }
  } else {
    // rest of the 20 ms frame
    if (CumulativeCountSinceRefresh + 4 < REFRESH_INTERVAL) {
      TimerServo.setOverflow(REFRESH_INTERVAL - CumulativeCountSinceRefresh);
    } else {
      TimerServo.setOverflow(4);
    }
    timerChannel = -1;
  }
}

static void TimerServoInit()
{
  TimerServo.setMode(1, TIMER_DISABLED, NC);
  TimerServo.setPrescaleFactor(TimerServo.getTimerClkFreq() / 1000000);
  TimerServo.setPreloadEnable(false);   // a new overflow must apply now, not one period later
  TimerServo.setOverflow(REFRESH_INTERVAL);
  TimerServo.attachInterrupt(Servo_PeriodElapsedCallback);
  TimerServo.resume();
}

static bool isTimerActive()
{
  for (uint8_t i = 0; i < SERVOS_PER_TIMER; i++) {
    if (servos[i].Pin.isActive) {
      return true;
    }
  }
  return false;
}

Servo::Servo()
{
  if (ServoCount < MAX_SERVOS) {
    this->servoIndex = ServoCount++;
    servos[this->servoIndex].ticks = usToTicks(DEFAULT_PULSE_WIDTH);
  } else {
    this->servoIndex = INVALID_SERVO;
  }
}

uint8_t Servo::attach(int pin)
{
  return this->attach(pin, MIN_PULSE_WIDTH, MAX_PULSE_WIDTH);
}

uint8_t Servo::attach(int pin, int min, int max)
{
  if (this->servoIndex < MAX_SERVOS) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    servos[this->servoIndex].Pin.nbr = pin;
    this->min = (MIN_PULSE_WIDTH - min) / 4;
    this->max = (MAX_PULSE_WIDTH - max) / 4;
    if (!isTimerActive()) {
      TimerServoInit();
    }
    servos[this->servoIndex].Pin.isActive = true;
  }
  return this->servoIndex;
}

void Servo::detach()
{
  if (this->servoIndex >= MAX_SERVOS) {
    return;
  }
  servos[this->servoIndex].Pin.isActive = false;
  if (!isTimerActive()) {
    TimerServo.pause();
  }
}

void Servo::write(int value)
{
  // values below MIN_PULSE_WIDTH are angles, the rest are pulse widths in us
  if (value < MIN_PULSE_WIDTH) {
    if (value < 0) {
      value = 0;
    } else if (value > 180) {
      value = 180;
    }
    value = map(value, 0, 180, SERVO_MIN(), SERVO_MAX());
  }
  writeMicroseconds(value);
}

void Servo::writeMicroseconds(int value)
{
  if (this->servoIndex < MAX_SERVOS) {
    if (value < SERVO_MIN()) {
      value = SERVO_MIN();
    } else if (value > SERVO_MAX()) {
      value = SERVO_MAX();
    }
    servos[this->servoIndex].ticks = usToTicks(value);
  }
}

int Servo::read()
{
  return map(readMicroseconds() + 1, SERVO_MIN(), SERVO_MAX(), 0, 180);
}

int Servo::readMicroseconds()
{
  if (this->servoIndex < MAX_SERVOS) {
    return ticksToUs(servos[this->servoIndex].ticks);
  }
  return 0;
}

bool Servo::attached()
{
  return this->servoIndex < MAX_SERVOS && servos[this->servoIndex].Pin.isActive;
}
