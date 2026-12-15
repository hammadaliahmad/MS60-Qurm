// Capsize handling (FW-15) and dry-bay monitoring (FW-25, FW-26, FW-27).
#pragma once
#include <stdint.h>
#include "../hal/hal.h"
#include "config.h"

namespace ms60 {

class CapsizeMonitor {
public:
    enum class State : uint8_t { Upright, Inverted, Kicking, Recovering };
    // Returns the motor action this tick: 0 none / let the mission drive,
    // otherwise the mission must stop the motors (and kick when kickSide >= 0).
    void update(const ImuSample& imu, uint32_t now);
    State state() const { return st_; }
    bool motorsInhibited() const { return st_ != State::Upright; }
    int kickSide() const { return kickSide_; }   // -1 none, 0 port, 1 stbd
    bool justCapsized() { bool v = evCapsize_; evCapsize_ = false; return v; }
    bool justRighted() { bool v = evRighted_; evRighted_ = false; return v; }
    uint8_t kicks() const { return kicks_; }

private:
    State st_ = State::Upright;
    uint32_t since_ = 0, uprightSince_ = 0, kickStart_ = 0;
    int kickSide_ = -1;
    uint8_t kicks_ = 0;
    bool evCapsize_ = false, evRighted_ = false;
};

class BayMonitor {
public:
    void update(const BayEnv& env, bool leak, uint32_t now);
    bool leak() const { return leak_; }
    bool humidityJump() const { return jump_; }
    bool ventBlocked() const { return vent_; }
    bool desiccantService() const { return desiccant_; }
    // Reference for the ideal-gas prediction, taken at lid closing / boot.
    void setReference(const BayEnv& e) { refP_ = e.pressure_kpa; refT_ = e.temp_c + 273.15f; haveRef_ = true; }

private:
    bool leak_ = false, jump_ = false, vent_ = false, desiccant_ = false;
    float refP_ = 0, refT_ = 0;
    bool haveRef_ = false;
    uint32_t ventSince_ = 0, humidSince_ = 0;
    // Humidity history, one sample per 10 min over 6 h for "rising".
    float rh_[36] = {0};
    int nRh_ = 0, headRh_ = 0;
    uint32_t lastRhMs_ = 0;
};

}  // namespace ms60
