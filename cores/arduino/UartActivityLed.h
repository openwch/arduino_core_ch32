// Optional board-level HardwareSerial activity indicators.
#ifndef UART_ACTIVITY_LED_H
#define UART_ACTIVITY_LED_H

#include "variant.h"

#if defined(UART_MODULE_ENABLED) && !defined(UART_MODULE_ONLY) && \
    (defined(SERIAL_TX_LED_PIN) || defined(SERIAL_RX_LED_PIN))

#ifndef SERIAL_LED_UART
#error "Define SERIAL_LED_UART to select the hardware UART for activity LEDs"
#endif
#if defined(SERIAL_TX_LED_PIN) && !defined(SERIAL_TX_LED_ACTIVE)
#error "Define SERIAL_TX_LED_ACTIVE (HIGH or LOW)"
#endif
#if defined(SERIAL_RX_LED_PIN) && !defined(SERIAL_RX_LED_ACTIVE)
#error "Define SERIAL_RX_LED_ACTIVE (HIGH or LOW)"
#endif

#define UART_ACTIVITY_LED_ENABLED 1

#ifndef SERIAL_LED_HOLD_MS
#define SERIAL_LED_HOLD_MS 30
#endif
#if SERIAL_LED_HOLD_MS < 1 || SERIAL_LED_HOLD_MS > 255
#error "SERIAL_LED_HOLD_MS must be in the range 1 to 255"
#endif

#ifdef __cplusplus
extern "C" {
#endif
void uartActivityLedTick(void);
#ifdef __cplusplus
}
#endif

#endif
#endif
