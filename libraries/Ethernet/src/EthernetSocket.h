/*
  Ethernet library for the CH32V4x7: the socket table the classes share (internal).
  Created 16 December 2026 by medtty
*/

#pragma once

#include <stdint.h>
#include "eth_driver.h"

// What the library knows about each WCHNET socket. The stack reports socket events
// (connect, disconnect, timeout) in Ethernet._poll(), which updates this table.
enum EthSockState : uint8_t {
  ETH_SOCK_FREE,        // not used by the library
  ETH_SOCK_CONNECTING,  // EthernetClient::connect() waits for SINT_STAT_CONNECT
  ETH_SOCK_OPEN,        // connected, handed to an EthernetClient
  ETH_SOCK_INCOMING,    // accepted by a listening socket, not handed out yet
  ETH_SOCK_CLOSED,      // the other side closed or it timed out; data may be left
  ETH_SOCK_LISTEN,      // EthernetServer's listening socket
  ETH_SOCK_UDP          // EthernetUDP
};

struct EthSock {
  volatile uint8_t state;
  volatile uint8_t gen;  // +1 on each new connection, so an old EthernetClient sees it's gone
};

extern EthSock ethSock[WCHNET_MAX_SOCKET_NUM];
extern uint8_t ethRecvBuf[WCHNET_MAX_SOCKET_NUM][RECE_BUF_LEN];

uint16_t ethEphemeralPort();
