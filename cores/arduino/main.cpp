#define ARDUINO_MAIN

#include "Arduino.h"
#include "debug.h"

#if defined(CH32X035) && defined(CH32X035_USB_ISP_AUTO)
#if !defined(CH32X035_USB_CDC)
#error "WCH-ISP (Auto USB CDC) requires USB support: USB CDC Serial."
#else
#include "USBSerial.h"
#endif
#endif


/*
 * \brief Main entry point of Arduino application
 */
int main( void )
{
    pre_init( );
#if defined(CH32X035) && defined(CH32X035_USB_CDC) && defined(CH32X035_USB_ISP_AUTO)
    // Keep the upload port available even if the sketch never calls Serial.begin().
    SerialUSB.begin(115200);
#endif
#if defined(USE_TINYUSB)
    if (TinyUSB_Device_Init) {
        TinyUSB_Device_Init(0);
    }
#endif
    setup( );
  
    do {
        loop( );
#if defined(USE_TINYUSB)
        if (TinyUSB_Device_Task) {
            TinyUSB_Device_Task();
        }
        if (TinyUSB_Device_FlushCDC) {
            TinyUSB_Device_FlushCDC();
        }
#endif
    } while (1);

    return 0;
}
