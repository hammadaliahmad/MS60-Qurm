#include "mesh.h"

#include <string.h>

namespace ms60 {

static constexpr uint16_t SEQ_PERSIST_STEP = 32;

void Mesh::begin(Board* b, uint8_t netId, MeshListener* l) {
    b_ = b; l_ = l; net_ = netId;
    me_ = b->nodeId();
    b->networkKey(key_);
    rng_ = 0x9E3779B9u ^ me_;
    // The sequence feeds the AES-CTR nonce, so it must never repeat across
    // reboots: persist every 32 frames and skip ahead on boot.
    uint16_t stored = 0;
    if (b->storeLoad("mesh_seq", &stored, sizeof stored) == sizeof stored)
        seq_ = uint16_t(stored + SEQ_PERSIST_STEP);
    b->storeSave("mesh_seq", &seq_, sizeof seq_);
}

uint32_t Mesh::rnd() {
    rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;
    return rng_;
}

bool Mesh::seen(uint16_t src, uint16_t seq) {
    uint32_t key = uint32_t(src) << 16 | seq;
    for (int i = 0; i < SEEN; i++)
        if (seen_[i] == key) return true;
    seen_[seenHead_] = key;
    seenHead_ = (seenHead_ + 1) % SEEN;
    return false;
}

bool Mesh::enqueue(const uint8_t* buf, uint8_t len, uint8_t prio, uint32_t notBefore) {
    if (qn_ == QLEN) {
        // Full: drop the lowest-priority queued frame if the new one beats it.
        size_t worst = 0;
        for (size_t i = 1; i < qn_; i++)
            if (q_[i].prio > q_[worst].prio) worst = i;
        if (q_[worst].prio <= prio) return false;
        q_[worst] = q_[--qn_];
    }
    Tx& t = q_[qn_++];
    memcpy(t.buf, buf, len);
    t.len = len; t.prio = prio; t.notBefore = notBefore;
    return true;
}

int32_t Mesh::send(uint16_t dst, MsgType type, const void* payload, uint8_t len, Priority p) {
    Frame f;
    f.net = net_; f.src = me_; f.dst = dst; f.seq = seq_; f.ttl = cfg::MESH_TTL; f.hops = 0;
    f.type = type; f.len = len;
    memcpy(f.payload, payload, len);
    uint8_t buf[cfg::MAX_FRAME];
    size_t n = encodeFrame(f, key_, buf, sizeof buf);
    if (!n || !enqueue(buf, uint8_t(n), p, 0)) return -1;
    seen(me_, seq_);  // don't relay our own frame when it echoes back
    uint16_t used = seq_++;
    if (seq_ % SEQ_PERSIST_STEP == 0) b_->storeSave("mesh_seq", &seq_, sizeof seq_);
    return used;
}

void Mesh::chargeAirtime(uint32_t now, uint32_t ms) {
    uint32_t minute = now / 60000;
    int i = minute % 60;
    if (bucketMinute_[i] != minute) { bucketMinute_[i] = minute; bucketMs_[i] = 0; }
    bucketMs_[i] += ms;
}

uint32_t Mesh::airtimeLastHourMs(uint32_t now) const {
    uint32_t minute = now / 60000, sum = 0;
    for (int i = 0; i < 60; i++)
        if (minute - bucketMinute_[i] < 60) sum += bucketMs_[i];
    return sum;
}

void Mesh::tick(uint32_t now) {
    // ---- receive
    uint8_t buf[cfg::MAX_FRAME];
    int16_t rssi = 0;
    int n;
    while ((n = b_->radioReceive(buf, sizeof buf, &rssi)) > 0) {
        Frame f;
        if (!decodeFrame(buf, size_t(n), key_, &f) || f.net != net_) continue;
        if (f.src == me_ || seen(f.src, f.seq)) continue;
        if (f.src == cfg::GATEWAY_ADDR) lastGateway_ = now;
        bool forMe = (f.dst == me_ || f.dst == cfg::BROADCAST_ADDR);
        if (forMe && l_) l_->onFrame(f, rssi);
        // Relay anything not addressed only to us. A random 50-450 ms delay
        // keeps neighbouring relays from colliding.
        if (f.dst != me_ && f.ttl > 1) {
            setFrameTtl(buf, f.ttl - 1, f.hops + 1);
            enqueue(buf, uint8_t(n), PRIO_RELAY, now + 50 + rnd() % 400);
        }
    }

    // ---- transmit the best ready frame, within the duty-cycle budget
    if (!qn_) return;
    int best = -1;
    for (size_t i = 0; i < qn_; i++) {
        if (int32_t(now - q_[i].notBefore) < 0) continue;
        if (best < 0 || q_[i].prio < q_[best].prio) best = int(i);
    }
    if (best < 0) return;
    Tx& t = q_[best];
    uint32_t air = b_->radioAirtimeMs(t.len);
    uint32_t budget = uint32_t(cfg::DUTY_CYCLE * cfg::DUTY_WINDOW_MS);
    uint32_t used = airtimeLastHourMs(now);
    // Relays may only use 70 % of the budget so the boat's own alerts and
    // SOS always have airtime left.
    uint32_t limit = t.prio == PRIO_RELAY ? budget * 7 / 10 : budget;
    if (used + air > limit) {
        if (t.prio == PRIO_RELAY) q_[best] = q_[--qn_];  // drop stale relays
        return;
    }
    if (b_->radioSend(t.buf, t.len)) {
        chargeAirtime(now, air);
        q_[best] = q_[--qn_];
    }
}

}  // namespace ms60
