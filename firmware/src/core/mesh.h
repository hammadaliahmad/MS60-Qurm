// LoRa mesh: managed flooding with TTL, duplicate suppression, randomised
// relay delay and a rolling duty-cycle budget (FW-21). Fleets are small
// (2 to 3 boats per 1 to 2 km, up to ~50 boats), so flooding is simpler and
// more robust in the creeks than a routing table.
#pragma once
#include <stdint.h>
#include "../hal/hal.h"
#include "protocol.h"

namespace ms60 {

class MeshListener {
public:
    virtual ~MeshListener() = default;
    virtual void onFrame(const Frame& f, int16_t rssi) = 0;
};

class Mesh {
public:
    enum Priority : uint8_t { PRIO_SOS = 0, PRIO_ALERT = 1, PRIO_NORMAL = 2, PRIO_RELAY = 3 };

    void begin(Board* b, uint8_t netId, MeshListener* l);
    // Queues a message. Returns the sequence number, or -1 if the queue is full.
    int32_t send(uint16_t dst, MsgType t, const void* payload, uint8_t len, Priority p = PRIO_NORMAL);
    void tick(uint32_t now);

    uint32_t airtimeLastHourMs(uint32_t now) const;
    float dutyUsed(uint32_t now) const { return airtimeLastHourMs(now) / float(cfg::DUTY_WINDOW_MS); }
    uint32_t lastGatewayHeardMs() const { return lastGateway_; }
    size_t queued() const { return qn_; }

private:
    struct Tx { uint8_t buf[cfg::MAX_FRAME]; uint8_t len; uint8_t prio; uint32_t notBefore; };
    bool seen(uint16_t src, uint16_t seq);
    bool enqueue(const uint8_t* buf, uint8_t len, uint8_t prio, uint32_t notBefore);
    uint32_t rnd();
    void chargeAirtime(uint32_t now, uint32_t ms);

    Board* b_ = nullptr;
    MeshListener* l_ = nullptr;
    uint8_t net_ = 0;
    uint16_t me_ = 0;
    uint16_t seq_ = 0;
    uint8_t key_[16] = {0};
    uint32_t rng_ = 1;

    static constexpr int QLEN = 16;
    Tx q_[QLEN];
    size_t qn_ = 0;

    static constexpr int SEEN = 64;
    uint32_t seen_[SEEN] = {0};  // src << 16 | seq
    int seenHead_ = 0;

    // Airtime ledger in 60 one-minute buckets.
    uint32_t bucketMs_[60] = {0};
    uint32_t bucketMinute_[60] = {0};
    uint32_t lastGateway_ = 0;
};

}  // namespace ms60
