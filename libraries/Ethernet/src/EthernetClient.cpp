/*
  Ethernet library for the CH32V4x7: EthernetClient (TCP), after the TCPClient
  example of the CH32V407 EVT (ETH/TCPClient).
  Created 16 December 2026 by medtty
*/

#include "Ethernet.h"
#include <string.h>
#include "EthernetSocket.h"

EthernetClient::EthernetClient(uint8_t sock) : _sock(sock)
{
  if (sock < WCHNET_MAX_SOCKET_NUM)
    _gen = ethSock[sock].gen;
}

// still the connection this object was made for (the stack reuses socket numbers)
bool EthernetClient::valid() const
{
  if (_sock >= WCHNET_MAX_SOCKET_NUM || ethSock[_sock].gen != _gen)
    return false;
  uint8_t st = ethSock[_sock].state;
  return st == ETH_SOCK_OPEN || st == ETH_SOCK_INCOMING || st == ETH_SOCK_CLOSED;
}

int EthernetClient::connect(IPAddress ip, uint16_t port)
{
  if (valid())
    stop();
  _sock = 0xFF;

  SOCK_INF inf;
  memset(&inf, 0, sizeof(inf));
  for (int i = 0; i < 4; i++)
    inf.IPAddr[i] = ip[i];
  inf.DesPort = port;
  inf.SourPort = ethEphemeralPort();
  inf.ProtoType = PROTO_TYPE_TCP;
  inf.RecvBufLen = RECE_BUF_LEN;  // the buffer itself is set on SINT_STAT_CONNECT, as in the EVT
  uint8_t id;
  if (WCHNET_SocketCreat(&id, &inf) != WCHNET_ERR_SUCCESS)
    return 0;
  ethSock[id].state = ETH_SOCK_CONNECTING;
  if (WCHNET_SocketConnect(id) != WCHNET_ERR_SUCCESS) {
    WCHNET_SocketClose(id, TCP_CLOSE_ABANDON);
    ethSock[id].state = ETH_SOCK_FREE;
    return 0;
  }

  unsigned long start = millis();
  while (ethSock[id].state == ETH_SOCK_CONNECTING && millis() - start < _timeout)
    Ethernet._poll();

  if (ethSock[id].state == ETH_SOCK_OPEN) {
    _sock = id;
    _gen = ethSock[id].gen;
    return 1;
  }
  if (ethSock[id].state == ETH_SOCK_CONNECTING)  // no answer: drop it without a FIN
    WCHNET_SocketClose(id, TCP_CLOSE_ABANDON);
  ethSock[id].state = ETH_SOCK_FREE;
  return 0;
}

int EthernetClient::connect(const char *host, uint16_t port)
{
  DNSClient dns;
  IPAddress ip;
  dns.begin(Ethernet.dnsServerIP());
  if (dns.getHostByName(host, ip) != 1)
    return 0;
  return connect(ip, port);
}

size_t EthernetClient::write(uint8_t b)
{
  return write(&b, 1);
}

size_t EthernetClient::write(const uint8_t *buf, size_t size)
{
  size_t done = 0;
  unsigned long last = millis();
  while (done < size) {
    if (!valid() || ethSock[_sock].state == ETH_SOCK_CLOSED)
      break;
    uint32_t len = size - done;
    if (WCHNET_SocketSend(_sock, (uint8_t *)buf + done, &len) == WCHNET_ERR_SUCCESS && len) {
      done += len;
      last = millis();
    }
    if (done < size) {
      Ethernet._poll();  // send window full: let ACKs come in
      if (millis() - last > 5000)
        break;
    }
  }
  if (done < size)
    setWriteError();
  return done;
}

int EthernetClient::available()
{
  if (!valid())
    return 0;
  Ethernet._poll();
  if (!valid())
    return 0;
  return (int)WCHNET_SocketRecvLen(_sock, NULL);
}

int EthernetClient::read()
{
  uint8_t b;
  return read(&b, 1) == 1 ? b : -1;
}

int EthernetClient::read(uint8_t *buf, size_t size)
{
  if (!valid() || size == 0)
    return -1;
  uint32_t len = WCHNET_SocketRecvLen(_sock, NULL);
  if (len == 0) {
    Ethernet._poll();
    if (!valid())
      return -1;
    len = WCHNET_SocketRecvLen(_sock, NULL);
    if (len == 0)
      return -1;
  }
  if (len > size)
    len = size;
  WCHNET_SocketRecv(_sock, buf, &len);  // copies and frees the bytes (window update)
  return (int)len;
}

int EthernetClient::peek()
{
  if (!valid() || WCHNET_SocketRecvLen(_sock, NULL) == 0)
    return -1;
  return *(uint8_t *)SocketInf[_sock].RecvReadPoint;
}

void EthernetClient::flush()
{
  Ethernet._poll();  // the stack sends right away; nothing is buffered here
}

void EthernetClient::stop()
{
  if (!valid()) {
    _sock = 0xFF;
    return;
  }
  uint8_t id = _sock;
  _sock = 0xFF;
  if (ethSock[id].state != ETH_SOCK_CLOSED) {
    WCHNET_SocketClose(id, TCP_CLOSE_NORMAL);  // FIN, as in the EVT
    unsigned long start = millis();
    while (ethSock[id].state != ETH_SOCK_CLOSED && millis() - start < 1000)
      Ethernet._poll();
    if (ethSock[id].state != ETH_SOCK_CLOSED)
      WCHNET_SocketClose(id, TCP_CLOSE_ABANDON);
  }
  ethSock[id].state = ETH_SOCK_FREE;
}

uint8_t EthernetClient::connected()
{
  if (!valid())
    return 0;
  if (ethSock[_sock].state != ETH_SOCK_CLOSED)
    return 1;
  return WCHNET_SocketRecvLen(_sock, NULL) > 0;
}

EthernetClient::operator bool()
{
  return valid();
}

IPAddress EthernetClient::remoteIP()
{
  if (!valid())
    return IPAddress(0, 0, 0, 0);
  const uint8_t *a = SocketInf[_sock].IPAddr;
  return IPAddress(a[0], a[1], a[2], a[3]);
}

uint16_t EthernetClient::remotePort()
{
  return valid() ? (uint16_t)SocketInf[_sock].DesPort : 0;
}

uint16_t EthernetClient::localPort()
{
  return valid() ? (uint16_t)SocketInf[_sock].SourPort : 0;
}
