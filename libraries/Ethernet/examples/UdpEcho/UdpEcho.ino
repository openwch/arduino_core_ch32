/*
  UDP echo for the CH32V407 EVT: gets an address over DHCP, then answers every
  packet sent to port 8888 with the same bytes. Prints who sent what.
  Created 16 December 2026 by medtty
*/

#include <Ethernet.h>
#include <EthernetUdp.h>

EthernetUDP udp;
char packet[ETHERNET_UDP_MAX + 1];

void setup() {
  Serial.begin(115200);
  if (Ethernet.begin() == 0) {
    Serial.println("DHCP failed");
    while (true) Ethernet.maintain();
  }
  udp.begin(8888);
  Serial.print("UDP echo at ");
  Serial.print(Ethernet.localIP());
  Serial.println(", port 8888");
}

void loop() {
  int size = udp.parsePacket();
  if (size > 0) {
    int n = udp.read(packet, ETHERNET_UDP_MAX);
    packet[n > 0 ? n : 0] = 0;
    Serial.print(size);
    Serial.print(" bytes from ");
    Serial.print(udp.remoteIP());
    Serial.print(":");
    Serial.print(udp.remotePort());
    Serial.print(": ");
    Serial.println(packet);
    udp.beginPacket(udp.remoteIP(), udp.remotePort());
    udp.write((const uint8_t *)packet, n);
    udp.endPacket();
  }
}
