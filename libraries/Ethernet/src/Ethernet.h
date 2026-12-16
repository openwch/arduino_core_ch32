/*
  Ethernet library for the CH32V4x7, on WCH's WCHNET stack (libwchnet.a and
  eth_driver.c from the ETH examples of the CH32V407 EVT).
  Created 16 December 2026 by medtty
*/

// Ethernet over the CH32V4x7's own MAC and 10M PHY (the RJ45 jack of the EVT board),
// with the classes of Arduino's Ethernet library: EthernetClient, EthernetServer,
// EthernetUDP and DNSClient. The stack runs when Ethernet.maintain() (or any call of
// these classes) runs, so call Ethernet.maintain() often, e.g. every loop().
#pragma once

#include <Arduino.h>
#include <IPAddress.h>
#include <Client.h>
#include <Server.h>
#include <Udp.h>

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
  void setDnsServerIP(const IPAddress dns);
  void MACAddress(uint8_t *mac);
  void setHostname(const char *name);  // before begin(); default "CH32V4x7"
  uint8_t libVersion();                // WCHNET library version (0x1B)

  // internal: run the stack once; called from the DHCP callback
  void _poll();
  void _dhcpDone(uint8_t status, const uint8_t *info);

private:
  bool startLib(uint8_t *mac, const uint8_t *ip, const uint8_t *gw, const uint8_t *mask);

  uint8_t _mac[6] = {0};
  uint8_t _ip[4] = {0}, _gw[4] = {0}, _mask[4] = {0}, _dns[4] = {0};
  bool _started = false;
  bool _dhcp = false;
  volatile uint8_t _dhcpState = 0;  // 0 waiting, 1 leased, 2 failed
  volatile bool _ipChanged = false;
  char _hostname[32] = "CH32V4x7";
};

extern EthernetClass Ethernet;

class EthernetClient : public Client {
public:
  EthernetClient() {}
  explicit EthernetClient(uint8_t sock);  // internal: wraps a connected socket

  int connect(IPAddress ip, uint16_t port) override;    // 1 connected, 0 failed
  int connect(const char *host, uint16_t port) override;
  size_t write(uint8_t b) override;
  size_t write(const uint8_t *buf, size_t size) override;
  int available() override;
  int read() override;
  int read(uint8_t *buf, size_t size) override;
  int peek() override;
  void flush() override;
  void stop() override;
  uint8_t connected() override;  // also true while received data is left to read
  operator bool() override;
  bool operator==(const EthernetClient &rhs) const { return _sock == rhs._sock && _gen == rhs._gen; }
  bool operator!=(const EthernetClient &rhs) const { return !(*this == rhs); }

  IPAddress remoteIP();
  uint16_t remotePort();
  uint16_t localPort();
  uint8_t getSocketNumber() const { return _sock; }
  void setConnectionTimeout(uint16_t ms) { _timeout = ms; }  // connect(), default 10 s

  using Print::write;

private:
  bool valid() const;
  uint8_t _sock = 0xFF;
  uint8_t _gen = 0;
  uint16_t _timeout = 10000;
};

class EthernetServer : public Server {
public:
  explicit EthernetServer(uint16_t port) : _port(port) {}
  void begin() override;
  void begin(uint16_t port);
  EthernetClient available();  // a connected client with data to read, or a false one
  EthernetClient accept();     // each new connection once, data or not
  size_t write(uint8_t b) override;
  size_t write(const uint8_t *buf, size_t size) override;  // to every connected client
  operator bool();

  using Print::write;

private:
  uint16_t _port;
  uint8_t _sock = 0xFF;
};

#define ETHERNET_UDP_MAX 1472  // largest UDP payload without IP fragments

class EthernetUDP : public UDP {
public:
  uint8_t begin(uint16_t port) override;  // 1 ok, 0 no socket free
  void stop() override;

  int beginPacket(IPAddress ip, uint16_t port) override;
  int beginPacket(const char *host, uint16_t port) override;
  int endPacket() override;  // 1 sent, 0 failed
  size_t write(uint8_t b) override;
  size_t write(const uint8_t *buf, size_t size) override;

  int parsePacket() override;  // size of the next received packet, 0 if none
  int available() override;
  int read() override;
  int read(unsigned char *buf, size_t len) override;
  int read(char *buf, size_t len) override { return read((unsigned char *)buf, len); }
  int peek() override;
  void flush() override;  // drop the rest of the current packet

  IPAddress remoteIP() override;
  uint16_t remotePort() override;
  uint16_t localPort() { return _port; }

  using Print::write;

  // internal: a packet from the stack (one waits while the sketch reads the last one)
  void _rx(uint32_t ip, uint16_t port, const uint8_t *buf, uint32_t len);

private:
  uint8_t _sock = 0xFF;
  uint16_t _port = 0;
  uint8_t _in[ETHERNET_UDP_MAX];
  volatile uint16_t _inLen = 0;
  uint8_t _inIp[4];
  uint16_t _inPort = 0;
  uint8_t _cur[ETHERNET_UDP_MAX];
  uint16_t _curLen = 0, _curPos = 0;
  uint8_t _curIp[4] = {0};
  uint16_t _curPort = 0;
  uint8_t _out[ETHERNET_UDP_MAX];
  uint16_t _outLen = 0;
  uint8_t _outIp[4];
  uint16_t _outPort = 0;
  bool _outOpen = false;
};

class DNSClient {
public:
  // port: 53 for a normal DNS server; another one only for a test server
  void begin(const IPAddress &dnsServer, uint16_t port = 53) { _server = dnsServer; _port = port; }
  // 1 found (or host is an address like "192.168.1.2"), 0 not found or timeout
  int getHostByName(const char *host, IPAddress &result, uint16_t timeout = 5000);

private:
  IPAddress _server;
  uint16_t _port = 53;
};
