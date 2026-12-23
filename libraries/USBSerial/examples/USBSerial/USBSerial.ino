// On CH32X035 select USB CDC Serial and the 48 MHz clock in Tools.
// When the port opens, prints a ready line and a 248-byte line (more than one
// 64-byte USB packet), then echoes back everything it receives.
// Modified 23 December 2026 by medtty (merged the USBSerialCheck test into this example)
bool wasConnected = false;
const char longLine[] =
    "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"
    "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"
    "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"
    "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz";

void setup() {
  Serial.begin(115200);
}

void loop() {
  if (Serial) {
    if (!wasConnected) {
      Serial.println("USB serial ready");
      Serial.println(longLine);
      wasConnected = true;
    }
    while (Serial.available()) {
      Serial.write(Serial.read());
    }
  } else {
    wasConnected = false;
  }
}
