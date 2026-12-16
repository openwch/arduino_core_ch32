/*
  DHCP address printer for the CH32V407 EVT: plug the RJ45 jack into a router,
  open the Serial Monitor at 115200, and ping the printed address from a PC.
  Created 16 December 2026 by medtty
*/

#include <Ethernet.h>

void setup() {
  Serial.begin(115200);
  Serial.println("Getting an address over DHCP...");
  if (Ethernet.begin() == 0) {  // no MAC given: the chip's own
    Serial.println("DHCP failed");
    if (Ethernet.linkStatus() == LinkOFF)
      Serial.println("No cable on the RJ45 jack");
    while (true) Ethernet.maintain();
  }
  Serial.print("My IP address: ");
  Serial.println(Ethernet.localIP());
}

void loop() {
  if (Ethernet.maintain() == 2) {  // DHCP gave a new address
    Serial.print("New IP address: ");
    Serial.println(Ethernet.localIP());
  }
}
