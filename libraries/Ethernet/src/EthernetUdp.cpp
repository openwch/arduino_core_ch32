/*
  Ethernet library for the CH32V4x7: EthernetUDP, after the UDPServer example of
  the CH32V407 EVT (ETH/UDPServer).
  Created 16 December 2026 by medtty
*/

#include "Ethernet.h"
#include <string.h>
#include "EthernetSocket.h"

static EthernetUDP *udpOwner[WCHNET_MAX_SOCKET_NUM];
__attribute__((aligned(4))) static uint8_t udpCreateBuf[4];  // placeholder until ModifyRecvBuf

// called by the stack from Ethernet._poll() (WCHNET_NetInput), not from an interrupt
static void udpRecv(struct _SOCK_INF *inf, uint32_t ip, uint16_t port, uint8_t *buf, uint32_t len)
{
  uint8_t id = inf->SockIndex;
  if (id < WCHNET_MAX_SOCKET_NUM && udpOwner[id])
    udpOwner[id]->_rx(ip, port, buf, len);
}

void EthernetUDP::_rx(uint32_t ip, uint16_t port, const uint8_t *buf, uint32_t len)
{
  if (_inLen)  // the last packet is still waiting for parsePacket(): drop this one
    return;
  if (len > ETHERNET_UDP_MAX)
    len = ETHERNET_UDP_MAX;
  for (int i = 0; i < 4; i++) {  // the address comes low byte first, as in the EVT
    _inIp[i] = ip & 0xFF;
    ip >>= 8;
  }
  _inPort = port;
  memcpy(_in, buf, len);
  _inLen = len ? len : 0xFFFF;  // 0xFFFF marks an empty datagram
}

uint8_t EthernetUDP::begin(uint16_t port)
{
  if (_sock != 0xFF)
    stop();
  SOCK_INF inf;
  memset(&inf, 0, sizeof(inf));
  inf.SourPort = port;
  inf.ProtoType = PROTO_TYPE_UDP;
  inf.RecvStartPoint = (uint32_t)udpCreateBuf;
  inf.RecvBufLen = sizeof(udpCreateBuf);
  inf.AppCallBack = udpRecv;
  uint8_t id;
  if (WCHNET_SocketCreat(&id, &inf) != WCHNET_ERR_SUCCESS)
    return 0;
  WCHNET_ModifyRecvBuf(id, (uint32_t)ethRecvBuf[id], RECE_BUF_LEN);
  udpOwner[id] = this;
  ethSock[id].state = ETH_SOCK_UDP;
  _sock = id;
  _port = port;
  _inLen = 0;
  _curLen = _curPos = 0;
  return 1;
}

void EthernetUDP::stop()
{
  if (_sock == 0xFF)
    return;
  WCHNET_SocketClose(_sock, TCP_CLOSE_NORMAL);
  udpOwner[_sock] = nullptr;
  ethSock[_sock].state = ETH_SOCK_FREE;
  _sock = 0xFF;
  _port = 0;
}

int EthernetUDP::beginPacket(IPAddress ip, uint16_t port)
{
  if (_sock == 0xFF && !begin(ethEphemeralPort()))
    return 0;
  for (int i = 0; i < 4; i++)
    _outIp[i] = ip[i];
  _outPort = port;
  _outLen = 0;
  _outOpen = true;
  return 1;
}

int EthernetUDP::beginPacket(const char *host, uint16_t port)
{
  DNSClient dns;
  IPAddress ip;
  dns.begin(Ethernet.dnsServerIP());
  if (dns.getHostByName(host, ip) != 1)
    return 0;
  return beginPacket(ip, port);
}

size_t EthernetUDP::write(uint8_t b)
{
  return write(&b, 1);
}

size_t EthernetUDP::write(const uint8_t *buf, size_t size)
{
  if (!_outOpen)
    return 0;
  if (size > (size_t)(ETHERNET_UDP_MAX - _outLen))
    size = ETHERNET_UDP_MAX - _outLen;
  memcpy(_out + _outLen, buf, size);
  _outLen += size;
  return size;
}

int EthernetUDP::endPacket()
{
  if (!_outOpen || _sock == 0xFF)
    return 0;
  _outOpen = false;
  uint32_t len = _outLen;
  unsigned long start = millis();
  // the first packet to a new address waits for its ARP reply: retry while the stack is busy
  while (WCHNET_SocketUdpSendTo(_sock, _out, &len, _outIp, _outPort) != WCHNET_ERR_SUCCESS) {
    if (millis() - start > 1000)
      return 0;
    Ethernet._poll();
    len = _outLen;
  }
  Ethernet._poll();
  return 1;
}

int EthernetUDP::parsePacket()
{
  Ethernet._poll();
  _curLen = _curPos = 0;
  if (!_inLen)
    return 0;
  uint16_t n = (_inLen == 0xFFFF) ? 0 : _inLen;
  memcpy(_cur, _in, n);
  memcpy(_curIp, _inIp, 4);
  _curPort = _inPort;
  _curLen = n;
  _inLen = 0;
  return n;
}

int EthernetUDP::available()
{
  return _curLen - _curPos;
}

int EthernetUDP::read()
{
  return (_curPos < _curLen) ? _cur[_curPos++] : -1;
}

int EthernetUDP::read(unsigned char *buf, size_t len)
{
  int n = _curLen - _curPos;
  if (n <= 0)
    return -1;
  if ((size_t)n > len)
    n = len;
  memcpy(buf, _cur + _curPos, n);
  _curPos += n;
  return n;
}

int EthernetUDP::peek()
{
  return (_curPos < _curLen) ? _cur[_curPos] : -1;
}

void EthernetUDP::flush()
{
  _curPos = _curLen;
}

IPAddress EthernetUDP::remoteIP()
{
  return IPAddress(_curIp[0], _curIp[1], _curIp[2], _curIp[3]);
}

uint16_t EthernetUDP::remotePort()
{
  return _curPort;
}
