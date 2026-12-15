// Twin reversible thrusters: power mixing, soft start, power caps (FW-18,
// FW-20), braking (FW-10), ESC heat derating (FW-16) and clog purge with
// single-thruster limp home (FW-14).
#pragma once
#include <math.h>
#include <stdint.h>
#include "../hal/hal.h"
#include "config.h"

namespace ms60 {

class Propulsion {
public:
    void begin(Board* b);
    // base: forward watts per side (negative = reverse); diff: + = turn to stbd.
    void drive(float baseW, float diffW);
    // Single-thruster limp home (FW-14): bang-bang on heading error (deg,
    // + = target is to starboard). Forward thrust from one offset thruster
    // yaws the bow away from its side; a gentle reverse yaws it back.
    void driveLimp(float baseW, float headingErrDeg);
    bool limping() const { return disabled_[0] != disabled_[1]; }
    void stop();                          // coast to zero (slewed)
    // FW-10: ESC active brake, then 3 W per side against the motion.
    void brake(uint32_t now, bool movingAhead = true);
    void reverse(float watts);            // straight reverse, both sides
    void kick(Side s, float watts);       // FW-15 inversion kick, bypasses slew
    void setCapW(float w) { capW_ = w; }  // per side, from energy / zone rules
    void softStart(uint32_t now) { rampStart_ = now; ramping_ = true; }
    void tick(uint32_t now, float dt);

    bool sideDisabled(Side s) const { return disabled_[int(s)]; }
    bool purging() const { return purgeUntil_[0] || purgeUntil_[1]; }
    bool hot() const { return hot_; }
    bool clogFailed(Side s) const { return disabled_[int(s)]; }
    uint8_t purgeCount(Side s) const { return purges_[int(s)]; }
    float appliedW(Side s) const { return applied_[int(s)]; }
    float totalW() const { return fabsf(applied_[0]) + fabsf(applied_[1]); }
    void clearFaults();
    // Events for the mission to report; read-and-clear.
    bool takePurgeEvent(Side* s);
    bool takeClogFailEvent(Side* s);

    static float expectedCurrent(float rpm);  // RPM table (calibrate on the bench)

private:
    void clogCheck(int i, const MotorTelemetry& t, uint32_t now);
    Board* b_ = nullptr;
    float want_[2] = {0, 0};
    float applied_[2] = {0, 0};
    float capW_ = cfg::MAX_THRUST_W_PER_SIDE;
    bool braking_ = false;
    bool brakeAhead_ = true;
    bool limpRev_ = false;
    uint32_t brakeStart_ = 0;
    bool ramping_ = false;
    uint32_t rampStart_ = 0;
    bool hot_ = false;
    bool kicking_[2] = {false, false};

    uint32_t overSince_[2] = {0, 0};
    uint32_t purgeUntil_[2] = {0, 0};
    uint32_t stallUntil_[2] = {0, 0};
    uint32_t lastPurgeEnd_[2] = {0, 0};
    uint8_t purges_[2] = {0, 0};
    bool disabled_[2] = {false, false};
    int8_t purgeEvent_ = -1, failEvent_ = -1;
};

}  // namespace ms60
