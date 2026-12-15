// Energy manager (FW-17, FW-18) and tide table.
#pragma once
#include <stdint.h>
#include "../hal/hal.h"
#include "config.h"
#include "protocol.h"

namespace ms60 {

enum class PowerMode : uint8_t { Full = 0, SenseOnly = 1, LowPower = 2 };

class EnergyManager {
public:
    void begin(Board* b);
    // Call at 1 Hz with the UTC time (0 if unknown).
    void tick(uint32_t now, uint32_t utc);
    PowerMode mode() const { return mode_; }
    bool propulsionAllowed() const { return soc_ > cfg::SOC_PROPULSION_FLOOR; }
    // Patrol minutes still allowed today (FW-18).
    float patrolMinutesLeft() const { return minutesLeft_; }
    void consumePatrol(float minutes) { minutesLeft_ = minutesLeft_ > minutes ? minutesLeft_ - minutes : 0; }
    void setOverride(uint16_t minutes) { override_ = minutes; }
    float soc() const { return soc_; }
    bool chargeTempFault() const { return chargeFault_; }
    float harvestAvgWh() const;

private:
    void newDay();
    Board* b_ = nullptr;
    PowerMode mode_ = PowerMode::Full;
    float soc_ = 1;
    float minutesLeft_ = cfg::NOMINAL_PATROL_MIN;
    uint16_t override_ = 0;
    bool chargeFault_ = false;
    // Harvest of the last 3 days (Wh), and today's running total.
    float harvest_[3] = {50, 50, 50};
    float today_ = 0;
    uint32_t day_ = 0;
    uint32_t lastMs_ = 0;
};

// Tide table pushed by the control centre. Height between events follows a
// half cosine. Patrol windows are "mid to high tide" (mission profile).
class TideTable {
public:
    void set(const MsgTide& t);
    bool known(uint32_t utc) const;
    float heightCm(uint32_t utc) const;
    // 0 unknown, 1 flood (rising), 2 ebb (falling), 3 slack (within 30 min of a turn)
    uint8_t phase(uint32_t utc) const;
    // True between mid tide and high water and down to mid tide again.
    bool patrolWindow(uint32_t utc) const;
private:
    bool bracket(uint32_t utc, int* i) const;
    MsgTide t_{};
};

}  // namespace ms60
