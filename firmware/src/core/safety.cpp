#include "safety.h"

#include <math.h>

namespace ms60 {

void CapsizeMonitor::update(const ImuSample& imu, uint32_t now) {
    if (!imu.valid) return;
    bool inverted = fabsf(imu.roll_deg) > cfg::INVERTED_ROLL_DEG;
    switch (st_) {
        case State::Upright:
            if (!inverted) { since_ = 0; break; }
            if (!since_) since_ = now;
            if (now - since_ > cfg::INVERTED_MOTOR_OFF_MS) {  // inverted > 2 s: motors off
                st_ = State::Inverted;
                evCapsize_ = true;
                kicks_ = 0;
            }
            break;
        case State::Inverted:
            if (!inverted) { st_ = State::Recovering; uprightSince_ = now; break; }
            if (now - since_ > cfg::INVERTED_KICK_MS) {         // still inverted at 20 s
                st_ = State::Kicking;
                kickStart_ = now;
                // Kick the side that rolls the boat back the short way.
                kickSide_ = imu.roll_deg > 0 ? 0 : 1;
                kicks_++;
            }
            break;
        case State::Kicking: {
            if (!inverted) { st_ = State::Recovering; uprightSince_ = now; kickSide_ = -1; break; }
            // 0.5 s pulses, alternating sides, 0.5 s pause between.
            uint32_t t = (now - kickStart_) % (2 * cfg::KICK_PULSE_MS);
            if (t < cfg::KICK_PULSE_MS) {
                if (kickSide_ < 0) { kickSide_ = (kicks_ & 1) ? 0 : 1; kicks_++; }
            } else {
                kickSide_ = -1;
            }
            break;
        }
        case State::Recovering:
            if (inverted) { st_ = State::Inverted; since_ = now; break; }
            if (now - uprightSince_ > cfg::UPRIGHT_RESTART_MS) {  // upright 10 s: restart
                st_ = State::Upright;
                since_ = 0;
                evRighted_ = true;
            }
            break;
    }
}

void BayMonitor::update(const BayEnv& e, bool leakProbe, uint32_t now) {
    if (leakProbe) leak_ = true;  // latched until service
    if (!e.valid) return;
    if (!haveRef_) setReference(e);

    // Humidity history every 10 min.
    if (!lastRhMs_ || now - lastRhMs_ >= 600000) {
        lastRhMs_ = now;
        float prev = nRh_ ? rh_[(headRh_ + 35) % 36] : e.humidity_pct;
        rh_[headRh_] = e.humidity_pct;
        headRh_ = (headRh_ + 1) % 36;
        if (nRh_ < 36) nRh_++;
        // Fault table: a humidity jump is a leak sign.
        if (e.humidity_pct - prev > cfg::HUMIDITY_JUMP_PCT) jump_ = true;
    }

    // FW-27: > 30 % for 24 h, or rising steadily over 6 h.
    if (e.humidity_pct > cfg::HUMIDITY_SERVICE_PCT) {
        if (!humidSince_) humidSince_ = now;
        if (now - humidSince_ >= cfg::HUMIDITY_SERVICE_MS) desiccant_ = true;
    } else humidSince_ = 0;
    if (nRh_ == 36) {
        float oldest = rh_[headRh_], newest = rh_[(headRh_ + 35) % 36];
        if (newest - oldest > 8.0f) desiccant_ = true;  // ASSUMED: +8 %RH in 6 h = rising
    }

    // FW-26: bay pressure vs ideal-gas prediction. A working ePTFE vent keeps
    // the bay near ambient; a blocked one makes it follow P = P0 * T / T0.
    // So a large deviation from *ambient* that matches the gas law means the
    // vent is blocked. Without an outside barometer, compare to the
    // reference: when pressure tracks the gas law > 3 kPa away from the
    // reference for 1 h, the vent is not breathing.
    float predicted = refP_ * (e.temp_c + 273.15f) / refT_;
    bool sealedLike = fabsf(e.pressure_kpa - refP_) > cfg::VENT_DEV_KPA &&
                      fabsf(e.pressure_kpa - predicted) < 1.0f;
    if (sealedLike) {
        if (!ventSince_) ventSince_ = now;
        if (now - ventSince_ >= cfg::VENT_DEV_MS) vent_ = true;
    } else ventSince_ = 0;
}

}  // namespace ms60
