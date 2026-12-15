#include "alerts.h"

#include <string.h>

namespace ms60 {

namespace {
#pragma pack(push, 1)
struct Persisted {
    uint16_t nextId;
    uint8_t n;
    MsgAlert a[cfg::ALERT_QUEUE_LEN];
};
#pragma pack(pop)
uint32_t retryDelayMs(uint8_t tries) {
    constexpr int L = sizeof(cfg::RETRY_MIN) / sizeof(cfg::RETRY_MIN[0]);
    uint16_t m = tries < L ? cfg::RETRY_MIN[tries] : cfg::RETRY_STEADY_MIN;
    return uint32_t(m) * 60000;
}
}  // namespace

void AlertStore::begin(Board* b) {
    b_ = b;
    static Persisted p;
    if (b->storeLoad("alerts", &p, sizeof p) == sizeof p && p.n <= cfg::ALERT_QUEUE_LEN) {
        nextId_ = p.nextId;
        n_ = p.n;
        // Reloaded alerts go out straight away after a reboot.
        for (uint8_t i = 0; i < n_; i++) e_[i] = {p.a[i], 0, 0};
    }
}

void AlertStore::persist() {
    static Persisted p;
    memset(&p, 0, sizeof p);
    p.nextId = nextId_;
    p.n = n_;
    for (uint8_t i = 0; i < n_; i++) p.a[i] = e_[i].a;
    b_->storeSave("alerts", &p, sizeof p);
}

uint16_t AlertStore::add(MsgAlert a, uint32_t now) {
    if (n_ == cfg::ALERT_QUEUE_LEN) {
        int drop = -1;
        for (int i = 0; i < n_; i++)
            if (e_[i].a.status == uint8_t(OilStatus::Clean) || e_[i].a.status == uint8_t(OilStatus::AlgaeBloom)) {
                drop = i; break;
            }
        if (drop < 0) drop = 0;  // all oil: drop the oldest (it has had the most retries)
        memmove(&e_[drop], &e_[drop + 1], sizeof(Entry) * (n_ - drop - 1));
        n_--;
    }
    a.alert_id = nextId_++;
    if (!nextId_) nextId_ = 1;
    e_[n_++] = {a, now, 0};  // FW-23: send at once
    persist();
    return a.alert_id;
}

bool AlertStore::ack(uint16_t id) {
    for (uint8_t i = 0; i < n_; i++)
        if (e_[i].a.alert_id == id) {
            memmove(&e_[i], &e_[i + 1], sizeof(Entry) * (n_ - i - 1));
            n_--;
            persist();
            return true;
        }
    return false;
}

bool AlertStore::due(uint32_t now, MsgAlert* out) {
    for (uint8_t i = 0; i < n_; i++)
        if (int32_t(now - e_[i].nextMs) >= 0) {
            *out = e_[i].a;
            e_[i].nextMs = now + retryDelayMs(e_[i].tries);
            if (e_[i].tries < 255) e_[i].tries++;
            return true;
        }
    return false;
}

bool AlertStore::addConfirmation(uint16_t id, OilStatus seen) {
    for (uint8_t i = 0; i < n_; i++)
        if (e_[i].a.alert_id == id) {
            if (seen == OilStatus::Suspected || seen == OilStatus::High) {
                e_[i].a.confirmed_by++;
                if (e_[i].a.status == uint8_t(OilStatus::Suspected)) {
                    e_[i].a.status = uint8_t(OilStatus::High);
                    e_[i].a.confidence_pct = 85;
                }
                e_[i].nextMs = 0;  // resend the upgrade now
                e_[i].tries = 0;
                persist();
            }
            return true;
        }
    return false;
}

}  // namespace ms60
