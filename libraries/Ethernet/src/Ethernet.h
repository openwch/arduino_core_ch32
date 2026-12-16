/*
  Ethernet library for the CH32V4x7, on WCH's WCHNET stack (libwchnet.a and
  eth_driver.c from the ETH examples of the CH32V407 EVT).
  Created 16 December 2026 by medtty
*/

// Ethernet over the CH32V4x7's own MAC and 10M PHY (the RJ45 jack of the EVT board).
// Call Ethernet.maintain() often (every loop()): it runs the network stack.
#pragma once

#include <Arduino.h>
#include <IPAddress.h>

#if !defined(CH32V4x7)
#error "Ethernet: this library is for the CH32V4x7 (built-in MAC and PHY)"
#endif

enum EthernetLinkStatus {
  Unknown,
  LinkON,
  LinkOFF
};

enum EthernetHardwareStatus {
  EthernetNoHardware,
  EthernetW5100,
  EthernetW5200,
  EthernetW5500,
  EthernetCH32
};

class EthernetClass {
public:
  // DHCP. mac = nullptr uses the chip's own MAC address. Returns 1 when an address
  // was leased, 0 on timeout (ms).
  int begin(uint8_t *mac = nullptr, unsigned long timeout = 60000);
  // Static address. dns, gateway and subnet default like Arduino's: x.x.x.1 and 255.255.255.0
  void begin(uint8_t *mac, IPAddress ip);
  void begin(uint8_t *mac, IPAddress ip, IPAddress dns);
  void begin(uint8_t *mac, IPAddress ip, IPAddress dns, IPAddress gateway);
  void begin(uint8_t *mac, IPAddress ip, IPAddress dns, IPAddress gateway, IPAddress subnet);

  // Runs the stack (receive, timers, DHCP renewal). Returns 0 like Arduino's when nothing
  // changed, 2 after a DHCP renewal or rebind gave a new address.
  int maintain();

  EthernetLinkStatus linkStatus();
  EthernetHardwareStatus hardwareStatus();

  IPAddress localIP();
  IPAddress subnetMask();
  IPAddress gatewayIP();
  IPAddress dnsServerIP();
  void MACAddress(uint8_t *mac);
  void setHostname(const char *name);  // before begin(); default "CH32V4x7"
  uint8_t libVersion();                // WCHNET library version (0x1B)

  // internal: called from the DHCP callback
  void _dhcpDone(uint8_t status, const uint8_t *info);

private:
  bool startLib(uint8_t *mac, const uint8_t *ip, const uint8_t *gw, const uint8_t *mask);
  void poll();

  uint8_t _mac[6] = {0};
  uint8_t _ip[4] = {0}, _gw[4] = {0}, _mask[4] = {0}, _dns[4] = {0};
  bool _started = false;
  bool _dhcp = false;
  volatile uint8_t _dhcpState = 0;  // 0 waiting, 1 leased, 2 failed
  volatile bool _ipChanged = false;
  char _hostname[32] = "CH32V4x7";
};

extern EthernetClass Ethernet;
