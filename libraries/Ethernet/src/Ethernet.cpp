/*
  Ethernet library for the CH32V4x7, on WCH's WCHNET stack.
  The start-up and main loop follow the DHCP example of the CH32V407 EVT (ETH/DHCP).
  Created 16 December 2026 by medtty
*/

#include "Ethernet.h"
#include <string.h>
#include "eth_driver.h"

extern "C" volatile uint32_t LocalTime;

EthernetClass Ethernet;

// Socket events the stack reported (SINT_STAT_*), kept for EthernetClient/Server/UDP.
volatile uint8_t ethSocketInt[WCHNET_MAX_SOCKET_NUM];

extern "C" void ETH_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
extern "C" void ETH_IRQHandler(void)
{
  WCHNET_ETHIsr();
}

static uint8_t dhcpCallback(uint8_t status, void *arg)
{
  Ethernet._dhcpDone(status, (const uint8_t *)arg);
  return status ? NoREADY : READY;
}

void EthernetClass::_dhcpDone(uint8_t status, const uint8_t *info)
{
  if (status) {
    _dhcpState = 2;
    return;
  }
  // info: IP, gateway, mask, DNS1, DNS2 (4 bytes each)
  if (_dhcpState == 1 && memcmp(_ip, info, 4) != 0)
    _ipChanged = true;
  memcpy(_ip, info, 4);
  memcpy(_gw, info + 4, 4);
  memcpy(_mask, info + 8, 4);
  memcpy(_dns, info + 12, 4);
  _dhcpState = 1;
}

bool EthernetClass::startLib(uint8_t *mac, const uint8_t *ip, const uint8_t *gw, const uint8_t *mask)
{
  if (mac)
    memcpy(_mac, mac, 6);
  else
    WCHNET_GetMacAddr(_mac);  // the chip's own address, from the factory ID
  memcpy(_ip, ip, 4);
  memcpy(_gw, gw, 4);
  memcpy(_mask, mask, 4);
  if (_started)
    return true;
  LocalTime = millis();
  if (ETH_LibInit(_ip, _gw, _mask, _mac) != WCHNET_ERR_SUCCESS)
    return false;
  _started = true;
  return true;
}

int EthernetClass::begin(uint8_t *mac, unsigned long timeout)
{
  static const uint8_t zero[4] = {0, 0, 0, 0};
  _dhcp = true;
  _dhcpState = 0;
  WCHNET_DHCPSetHostname(_hostname);
  if (!startLib(mac, zero, zero, zero))
    return 0;
  if (WCHNET_DHCPStart(dhcpCallback) != WCHNET_ERR_SUCCESS)
    return 0;
  unsigned long start = millis();
  while (_dhcpState != 1 && millis() - start < timeout)
    poll();
  return _dhcpState == 1 ? 1 : 0;
}

void EthernetClass::begin(uint8_t *mac, IPAddress ip)
{
  IPAddress dns = ip;
  dns[3] = 1;
  begin(mac, ip, dns);
}

void EthernetClass::begin(uint8_t *mac, IPAddress ip, IPAddress dns)
{
  IPAddress gateway = ip;
  gateway[3] = 1;
  begin(mac, ip, dns, gateway);
}

void EthernetClass::begin(uint8_t *mac, IPAddress ip, IPAddress dns, IPAddress gateway)
{
  begin(mac, ip, dns, gateway, IPAddress(255, 255, 255, 0));
}

void EthernetClass::begin(uint8_t *mac, IPAddress ip, IPAddress dns, IPAddress gateway, IPAddress subnet)
{
  uint8_t a[4], g[4], m[4];
  for (int i = 0; i < 4; i++) {
    a[i] = ip[i];
    g[i] = gateway[i];
    m[i] = subnet[i];
    _dns[i] = dns[i];
  }
  _dhcp = false;
  startLib(mac, a, g, m);
}

void EthernetClass::poll()
{
  LocalTime = millis();  // the stack's clock (the EVT counts it in a TIM2 interrupt)
  WCHNET_MainTask();
  if (WCHNET_QueryGlobalInt()) {
    uint8_t st = WCHNET_GetGlobalInt();
    if (st & GINT_STAT_SOCKET) {
      for (uint8_t i = 0; i < WCHNET_MAX_SOCKET_NUM; i++) {
        uint8_t s = WCHNET_GetSocketInt(i);
        if (s)
          ethSocketInt[i] |= s;
      }
    }
  }
}

int EthernetClass::maintain()
{
  if (!_started)
    return 0;
  poll();
  if (_ipChanged) {
    _ipChanged = false;
    return 2;  // DHCP_CHECK_RENEW_OK, as in Arduino's library
  }
  return 0;
}

EthernetLinkStatus EthernetClass::linkStatus()
{
  if (!_started)
    return Unknown;
  poll();
  return (WCHNET_GetPHYStatus() & PHY_Linked_Status) ? LinkON : LinkOFF;
}

EthernetHardwareStatus EthernetClass::hardwareStatus()
{
  return EthernetCH32;
}

IPAddress EthernetClass::localIP() { return IPAddress(_ip[0], _ip[1], _ip[2], _ip[3]); }
IPAddress EthernetClass::subnetMask() { return IPAddress(_mask[0], _mask[1], _mask[2], _mask[3]); }
IPAddress EthernetClass::gatewayIP() { return IPAddress(_gw[0], _gw[1], _gw[2], _gw[3]); }
IPAddress EthernetClass::dnsServerIP() { return IPAddress(_dns[0], _dns[1], _dns[2], _dns[3]); }

void EthernetClass::MACAddress(uint8_t *mac)
{
  if (!_started && _mac[0] == 0 && _mac[1] == 0 && _mac[2] == 0)
    WCHNET_GetMacAddr(_mac);
  memcpy(mac, _mac, 6);
}

void EthernetClass::setHostname(const char *name)
{
  strncpy(_hostname, name, sizeof(_hostname) - 1);
  _hostname[sizeof(_hostname) - 1] = 0;
}

uint8_t EthernetClass::libVersion()
{
  return WCHNET_GetVer();
}
