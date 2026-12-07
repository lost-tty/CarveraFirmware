#ifndef WIFIPEER_H
#define WIFIPEER_H

#include "Endpoint.h"

#include <cstddef>
#include <cstdint>

class TxSource;

// A client's share of the link's one output ring: its frames wait there with every client's,
// and a download frame goes out once the bytes written before it have.
struct TxRing {
    volatile uint32_t queued = 0;        // bytes of its frames in the ring
    uint8_t slot = 0xFF;                 // its place among the clients the task serves
    volatile uint8_t gen = 0;            // frames from before a discard carry an older one
    TxSource* volatile source = nullptr;
    uint32_t source_at = 0;              // the ring's head when it came
    size_t source_sent = 0;
    volatile uint32_t moved_at = 0;      // a tick: when the client last took something
    volatile uint32_t dropped = 0;       // frames that found no room
};

// A client as the wifi link sees it: where its bytes go.
struct WifiPeer {
    Endpoint who;
    uint8_t link = 0;
    volatile uint32_t rx_bytes = 0, tx_bytes = 0;   // since it connected, for wifi clients
    TxRing tx;

    bool live() const { return who.port != 0; }
    bool is(const uint8_t ip[4], uint16_t port) const { return who == Endpoint(ip, port); }
};

#endif
