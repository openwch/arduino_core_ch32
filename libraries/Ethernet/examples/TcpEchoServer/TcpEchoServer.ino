/*
  TCP echo server for the CH32V407 EVT: gets an address over DHCP, then sends back
  everything a client sends to port 23. Try it from a PC on the same router:
  "telnet <printed IP>" or "ncat <printed IP> 23".
  Created 16 December 2026 by medtty
*/

#include <Ethernet.h>

EthernetServer server(23);

void setup() {
  Serial.begin(115200);
  if (Ethernet.begin() == 0) {
    Serial.println("DHCP failed");
    while (true) Ethernet.maintain();
  }
  server.begin();
  Serial.print("Echo server at ");
  Serial.print(Ethernet.localIP());
  Serial.println(", port 23");
}

void loop() {
  EthernetClient client = server.accept();  // a new connection, once
  if (client) {
    Serial.print("Client from ");
    Serial.println(client.remoteIP());
    client.println("Hello from the CH32V407, I send back what you type.");
    while (client.connected()) {
      while (client.available()) client.write(client.read());
    }
    client.stop();
    Serial.println("Client gone");
  }
  Ethernet.maintain();
}
