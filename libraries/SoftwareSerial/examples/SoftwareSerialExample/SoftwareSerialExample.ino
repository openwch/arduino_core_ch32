/*
  SoftwareSerialExample: a second serial port on PA0 (RX) and PA1 (TX) (PC1/PC2 on the V003).
  Whatever comes in on it goes to Serial, and what you type in the Serial Monitor goes out on it.
  Created 21 December 2026 by medtty
*/

#include <SoftwareSerial.h>

#if defined(CH32V00x)
SoftwareSerial mySerial(PC1, PC2);  // RX, TX
#else
SoftwareSerial mySerial(PA0, PA1);  // RX, TX
#endif

void setup() {
  Serial.begin(115200);
  mySerial.begin(9600);
  mySerial.println("Hello from SoftwareSerial");
}

void loop() {
  if (mySerial.available()) {
    Serial.write(mySerial.read());
  }
  if (Serial.available()) {
    mySerial.write(Serial.read());
  }
}
