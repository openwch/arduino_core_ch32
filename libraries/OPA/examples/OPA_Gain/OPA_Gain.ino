/*
  OPA_Gain: the DAC puts 0.3 V on PA4, a wire takes it to the OPA + input PB12, and the
  OPA amplifies it 4 times to PB1 (about 1.2 V). The ADC reads PA4 and PB1 (PB12 has no ADC).
  Wiring: PA4 -> PB12. CH32V4x7.
  Created 21 December 2026 by medtty
*/

#include <OPA.h>

void setup() {
  Serial.begin(115200);
  analogWriteResolution(12);
  analogReadResolution(12);
  analogWrite(PA4_ALT2, 372);      // PA4 as DAC output: 372/4095 * 3.3 V = 0.3 V
  OPA_1.beginPGA(PB12, PB1, 4);    // gain 4: + PB12, out PB1
}

void loop() {
  Serial.print("in ");
  Serial.print(analogReadVoltage(PA4));
  Serial.print(" mV, out ");
  Serial.print(analogReadVoltage(PB1));
  Serial.println(" mV");
  delay(1000);
}
