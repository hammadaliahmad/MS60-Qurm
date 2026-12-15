#include "propulsion.h"

#include <math.h>
#include "geo.h"

// Single-thruster limp-home steering (tune in the test tank).
#ifndef LIMP_REV_W
#define LIMP_REV_W 1.2f
#endif
#ifndef LIMP_FWD_K
#define LIMP_FWD_K 1.5f
#endif
#ifndef LIMP_HI
#define LIMP_HI 10.0f
#endif
#ifndef LIMP_LO
#define LIMP_LO 5.0f
#endif

namespace ms60 {

void Propulsion::begin(Board* b) { b_ = b; }

float Propulsion::expectedCurrent(float rpm) {
    // ASSUMED placeholder table: replace with bench data for the NAB prop in
    // its duct (current at 12.8 V against RPM, clean grates).
    static const float r[] = {0, 1000, 2000, 3000, 4000, 5000};
    static const float a[] = {0.02f, 0.04f, 0.10f, 0.22f, 0.40f, 0.65f};
    float x = fabsf(rpm);
    for (int i = 1; i < 6; i++)
        if (x <= r[i]) return a[i - 1] + (a[i] - a[i - 1]) * (x - r[i - 1]) / (r[i] - r[i - 1]);
    return a[5];
}

void Propulsion::drive(float base, float diff) {
    braking_ = false;
    kicking_[0] = kicking_[1] = false;
    want_[0] = disabled_[0] ? 0 : base + diff * 0.5f;
    want_[1] = disabled_[1] ? 0 : base - diff * 0.5f;
}

void Propulsion::driveLimp(float base, float err) {
    braking_ = false;
    kicking_[0] = kicking_[1] = false;
    // Hysteresis: back until the bow has swung past the course, then drive
    // ahead while it swings back across it.
    const float fwd = fmaxf(base * LIMP_FWD_K, 1.0f), rev = -LIMP_REV_W;
    float e = disabled_[0] ? err : -err;   // + = bow must swing towards the working side
    if (!limpRev_ && e > LIMP_HI) limpRev_ = true;
    else if (limpRev_ && e < LIMP_LO) limpRev_ = false;
    if (disabled_[0] && !disabled_[1]) {
        want_[0] = 0;
        want_[1] = limpRev_ ? rev : fwd;
    } else if (disabled_[1] && !disabled_[0]) {
        want_[1] = 0;
        want_[0] = limpRev_ ? rev : fwd;
    } else {
        want_[0] = want_[1] = 0;
    }
}

void Propulsion::stop() { braking_ = false; want_[0] = want_[1] = 0; kicking_[0] = kicking_[1] = false; }

void Propulsion::brake(uint32_t now, bool ahead) {
    if (!braking_ || ahead != brakeAhead_) { braking_ = true; brakeStart_ = now; brakeAhead_ = ahead; }
}

void Propulsion::reverse(float w) {
    braking_ = false;
    want_[0] = disabled_[0] ? 0 : -fabsf(w);
    want_[1] = disabled_[1] ? 0 : -fabsf(w);
}

void Propulsion::kick(Side s, float w) {
    int i = int(s);
    kicking_[i] = true;
    want_[i] = w;
    want_[1 - i] = 0;
}

void Propulsion::clearFaults() {
    for (int i = 0; i < 2; i++) { disabled_[i] = false; purges_[i] = 0; overSince_[i] = 0; }
}

bool Propulsion::takePurgeEvent(Side* s) {
    if (purgeEvent_ < 0) return false;
    *s = Side(purgeEvent_); purgeEvent_ = -1; return true;
}
bool Propulsion::takeClogFailEvent(Side* s) {
    if (failEvent_ < 0) return false;
    *s = Side(failEvent_); failEvent_ = -1; return true;
}

void Propulsion::clogCheck(int i, const MotorTelemetry& t, uint32_t now) {
    if (disabled_[i] || purgeUntil_[i] || stallUntil_[i]) return;
    // Stall (FW-16): stop 2 s, then purge.
    if (t.stalled && fabsf(applied_[i]) > 0.2f) {
        stallUntil_[i] = now + cfg::STALL_STOP_MS;
        return;
    }
    bool over = fabsf(t.rpm) > 500 && t.current_a > expectedCurrent(t.rpm) * (1 + cfg::CLOG_CURRENT_EXCESS);
    if (!over) { overSince_[i] = 0; return; }
    if (!overSince_[i]) overSince_[i] = now;
    if (now - overSince_[i] < cfg::CLOG_DETECT_MS) return;
    overSince_[i] = 0;
    // Purges within 2 minutes of the last count as a failed purge.
    if (lastPurgeEnd_[i] && now - lastPurgeEnd_[i] > 120000) purges_[i] = 0;
    if (purges_[i] >= cfg::CLOG_MAX_PURGES) {
        disabled_[i] = true;
        failEvent_ = int8_t(i);
        return;
    }
    purges_[i]++;
    purgeUntil_[i] = now + cfg::CLOG_PURGE_MS;
    purgeEvent_ = int8_t(i);
}

void Propulsion::tick(uint32_t now, float dt) {
    float target[2] = {want_[0], want_[1]};

    // Braking (FW-10): 300 ms ESC active brake, then 3 W reverse per side
    // until the caller stops it.
    bool activeBrake = false;
    if (braking_) {
        if (now - brakeStart_ < 300) activeBrake = true;
        else target[0] = target[1] = brakeAhead_ ? -cfg::REVERSE_BRAKE_W : cfg::REVERSE_BRAKE_W;
    }

    // ESC heat (FW-16), with 10 C hysteresis on the hard stop.
    float hottest = 0;
    MotorTelemetry tel[2] = {b_->motor(Side::Port), b_->motor(Side::Stbd)};
    for (auto& t : tel) hottest = fmaxf(hottest, t.esc_temp_c);
    if (hottest >= cfg::ESC_STOP_C) hot_ = true;
    else if (hottest < cfg::ESC_STOP_C - 10) hot_ = false;
    float heat = hot_ ? 0.0f
                      : clampf(1.0f - (hottest - cfg::ESC_DERATE_C) / (cfg::ESC_STOP_C - cfg::ESC_DERATE_C), 0, 1);

    float ramp = 1;
    if (ramping_) {
        ramp = clampf(float(now - rampStart_) / cfg::SOFT_START_MS, 0, 1);
        if (ramp >= 1) ramping_ = false;
    }

    for (int i = 0; i < 2; i++) {
        clogCheck(i, tel[i], now);
        float w = target[i];
        if (purgeUntil_[i]) {
            if (int32_t(now - purgeUntil_[i]) >= 0) { purgeUntil_[i] = 0; lastPurgeEnd_[i] = now; }
            else w = -2.0f;  // 3 s reverse purge
        }
        if (stallUntil_[i]) {
            w = 0;
            if (int32_t(now - stallUntil_[i]) >= 0) {
                stallUntil_[i] = 0;
                purgeUntil_[i] = now + cfg::CLOG_PURGE_MS;
                purgeEvent_ = int8_t(i);
            }
        }
        if (disabled_[i]) w = 0;
        // Caps: energy/zone cap applies to forward; reverse braking may use 3 W.
        float cap = kicking_[i] ? cfg::MAX_THRUST_W_PER_SIDE : fmaxf(capW_, braking_ ? cfg::REVERSE_BRAKE_W : 0);
        float revCap = fmaxf(capW_, braking_ ? cfg::REVERSE_BRAKE_W : 0);
        w = clampf(w, -fminf(revCap, cfg::MAX_THRUST_W_PER_SIDE), cap);
        w *= heat * (kicking_[i] ? 1 : ramp);
        // Slew limit, except for braking and kicks which must be immediate.
        float step = cfg::POWER_SLEW_W_PER_S * dt;
        if (!braking_ && !kicking_[i] && !purgeUntil_[i]) w = clampf(w, applied_[i] - step, applied_[i] + step);
        applied_[i] = w;
        if (activeBrake) { b_->brake(Side(i)); applied_[i] = 0; }
        else b_->setMotorPower(Side(i), w);
    }
}

}  // namespace ms60
