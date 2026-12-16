/*
  Ethernet library for the CH32V4x7: EthernetServer (TCP), after the TCPServer
  example of the CH32V407 EVT (ETH/TCPServer).
  Created 16 December 2026 by medtty
*/

#include "Ethernet.h"
#include <string.h>
#include "EthernetSocket.h"

void EthernetServer::begin(uint16_t port)
{
  _port = port;
  begin();
}

void EthernetServer::begin()
{
  if (_sock != 0xFF)
    return;
  SOCK_INF inf;
  memset(&inf, 0, sizeof(inf));
  inf.SourPort = _port;
  inf.ProtoType = PROTO_TYPE_TCP;
  uint8_t id;
  if (WCHNET_SocketCreat(&id, &inf) != WCHNET_ERR_SUCCESS)
    return;
  if (WCHNET_SocketListen(id) != WCHNET_ERR_SUCCESS) {
    WCHNET_SocketClose(id, TCP_CLOSE_ABANDON);
    return;
  }
  ethSock[id].state = ETH_SOCK_LISTEN;
  _sock = id;
}

// a connection the stack accepted on this server's port
static bool ours(uint8_t id, uint16_t port, uint8_t listenSock)
{
  if (id == listenSock || SocketInf[id].ProtoType != PROTO_TYPE_TCP || SocketInf[id].SourPort != port)
    return false;
  uint8_t st = ethSock[id].state;
  return st == ETH_SOCK_INCOMING || st == ETH_SOCK_OPEN || st == ETH_SOCK_CLOSED;
}

EthernetClient EthernetServer::accept()
{
  if (_sock == 0xFF)
    return EthernetClient();
  Ethernet._poll();
  for (uint8_t i = 0; i < WCHNET_MAX_SOCKET_NUM; i++) {
    if (ethSock[i].state == ETH_SOCK_INCOMING && ours(i, _port, _sock)) {
      ethSock[i].state = ETH_SOCK_OPEN;
      return EthernetClient(i);
    }
  }
  return EthernetClient();
}

EthernetClient EthernetServer::available()
{
  if (_sock == 0xFF)
    return EthernetClient();
  Ethernet._poll();
  for (uint8_t i = 0; i < WCHNET_MAX_SOCKET_NUM; i++) {
    if (ours(i, _port, _sock) && WCHNET_SocketRecvLen(i, NULL) > 0) {
      if (ethSock[i].state == ETH_SOCK_INCOMING)
        ethSock[i].state = ETH_SOCK_OPEN;
      return EthernetClient(i);
    }
  }
  return EthernetClient();
}

size_t EthernetServer::write(uint8_t b)
{
  return write(&b, 1);
}

size_t EthernetServer::write(const uint8_t *buf, size_t size)
{
  if (_sock == 0xFF)
    return 0;
  Ethernet._poll();
  for (uint8_t i = 0; i < WCHNET_MAX_SOCKET_NUM; i++) {
    if (ours(i, _port, _sock) && ethSock[i].state != ETH_SOCK_CLOSED) {
      EthernetClient c(i);
      c.write(buf, size);
    }
  }
  return size;
}

EthernetServer::operator bool()
{
  return _sock != 0xFF;
}
