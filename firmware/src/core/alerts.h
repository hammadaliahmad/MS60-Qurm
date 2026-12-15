// Store-and-forward alert queue (FW-22). Every alert has an ID and stays in
// flash until the gateway acknowledges it; retries at 1, 2, 5, 10 min, then
// every 15 min.
#pragma once
#include <stdint.h>
#include "../hal/hal.h"
#include "config.h"
#include "protocol.h"

namespace ms60 {

class AlertStore {
public:
    void begin(Board* b);
    // Adds an alert and returns its ID. The oldest CLEAN/ALGAE entry is
    // dropped first if the queue is full, never an oil alert.
    uint16_t add(MsgAlert a, uint32_t now);
    bool ack(uint16_t id);
    // Returns the next alert due for (re)transmission, if any.
    bool due(uint32_t now, MsgAlert* out);
    uint8_t pending() const { return n_; }
    uint32_t lastAckMs() const { return lastAck_; }
    // Mesh confirmation (FW-23) upgrades a queued alert in place.
    bool addConfirmation(uint16_t id, OilStatus seen);

private:
    struct Entry { MsgAlert a; uint32_t nextMs; uint8_t tries; };
    void persist();
    Board* b_ = nullptr;
    Entry e_[cfg::ALERT_QUEUE_LEN];
    uint8_t n_ = 0;
    uint16_t nextId_ = 1;
    uint32_t lastAck_ = 0;
};

}  // namespace ms60
