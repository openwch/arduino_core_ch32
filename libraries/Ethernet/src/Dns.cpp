/*
  Ethernet library for the CH32V4x7: DNSClient on WCHNET's resolver, after the DNS
  example of the CH32V407 EVT (ETH/DNS).
  Created 16 December 2026 by medtty
*/

#include "Ethernet.h"
#include <string.h>
#include "EthernetSocket.h"

// One lookup at a time; static so a late callback after a timeout writes nowhere harmful.
static struct {
  volatile uint8_t state;  // 0 waiting, 1 found, 2 failed
  uint8_t ip[4];
  uint8_t id;              // which lookup the callback belongs to
} dnsReq;

static void dnsFound(const char *name, uint8_t *ipaddr, void *arg)
{
  (void)name;
  if ((uint8_t)(uintptr_t)arg != dnsReq.id)
    return;  // an old lookup that already timed out
  if (ipaddr) {
    for (int i = 0; i < 4; i++)
      dnsReq.ip[i] = ipaddr[i];
    dnsReq.state = 1;
  } else {
    dnsReq.state = 2;
  }
}

int DNSClient::getHostByName(const char *host, IPAddress &result, uint16_t timeout)
{
  if (result.fromString(host))
    return 1;

  // set the server once (WCHNET_InitDNS sets up its UDP socket each time)
  static uint8_t server[4];
  static uint16_t port = 0;
  static bool started = false;
  uint8_t s[4] = {_server[0], _server[1], _server[2], _server[3]};
  if (!started || memcmp(s, server, 4) != 0 || port != _port) {
    if (started)
      WCHNET_DNSStop();
    memcpy(server, s, 4);
    port = _port;
    WCHNET_InitDNS(server, port);
    started = true;
  }

  dnsReq.id++;
  dnsReq.state = 0;
  uint8_t addr[4];
  uint8_t err = WCHNET_HostNameGetIp(host, addr, dnsFound, (void *)(uintptr_t)dnsReq.id);
  if (err == WCHNET_ERR_SUCCESS) {  // already in the stack's table
    result = IPAddress(addr[0], addr[1], addr[2], addr[3]);
    return 1;
  }
  if (err != WCHNET_ERR_INPROGRESS)
    return 0;
  unsigned long start = millis();
  while (dnsReq.state == 0 && millis() - start < timeout)
    Ethernet._poll();
  if (dnsReq.state != 1)
    return 0;
  result = IPAddress(dnsReq.ip[0], dnsReq.ip[1], dnsReq.ip[2], dnsReq.ip[3]);
  return 1;
}
