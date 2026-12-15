#include "energy.h"

#include <math.h>
#include "geo.h"

namespace ms60 {

void EnergyManager::begin(Board* b) {
    b_ = b;
    float saved[3];
    if (b->storeLoad("harvest", saved, sizeof saved) == sizeof saved)
        for (int i = 0; i < 3; i++) harvest_[i] = saved[i];
}

float EnergyManager::harvestAvgWh() const { return (harvest_[0] + harvest_[1] + harvest_[2]) / 3; }

void EnergyManager::newDay() {
    harvest_[2] = harvest_[1];
    harvest_[1] = harvest_[0];
    harvest_[0] = today_;
    today_ = 0;
    b_->storeSave("harvest", harvest_, sizeof harvest_);
    // Patrol minutes for the coming day: energy above the 40 % sense-only
    // line plus the expected harvest, minus the 24 h electronics load.
    float aboveWh = (soc_ - cfg::SOC_SENSE_ONLY) * cfg::BATTERY_WH;
    float spare = aboveWh + harvestAvgWh() - cfg::IDLE_W * 24;
    float extraW = cfg::PATROL_W - cfg::IDLE_W;
    float m = spare > 0 ? spare / extraW * 60 : 0;
    minutesLeft_ = clampf(m, 0, 240);
    if (override_) minutesLeft_ = override_;
}

void EnergyManager::tick(uint32_t now, uint32_t utc) {
    BatteryInfo bi = b_->battery();
    soc_ = bi.soc;
    float dt = lastMs_ ? (now - lastMs_) / 1000.0f : 0;
    lastMs_ = now;
    today_ += bi.charge_w * dt / 3600.0f;

    // Day boundary at local midnight (UAE = UTC+4).
    if (utc) {
        uint32_t day = (utc + 4 * 3600) / 86400;
        if (day_ && day != day_) newDay();
        day_ = day;
    }

    // FW-17 charge temperature window.
    float t = bi.cell_temp_c;
    if (t < cfg::CHARGE_MIN_C || t > cfg::CHARGE_STOP_C) { b_->setChargeLimit(0); chargeFault_ = true; }
    else if (t > cfg::CHARGE_DERATE_C) {
        b_->setChargeLimit(1.0f - (t - cfg::CHARGE_DERATE_C) / (cfg::CHARGE_STOP_C - cfg::CHARGE_DERATE_C));
        chargeFault_ = false;
    } else { b_->setChargeLimit(1); chargeFault_ = false; }

    // FW-18 modes, with 3 % hysteresis.
    switch (mode_) {
        case PowerMode::Full:
            if (soc_ < cfg::SOC_SENSE_ONLY) mode_ = PowerMode::SenseOnly;
            break;
        case PowerMode::SenseOnly:
            if (soc_ < cfg::SOC_LOW_POWER) mode_ = PowerMode::LowPower;
            else if (soc_ > cfg::SOC_SENSE_ONLY + 0.03f) mode_ = PowerMode::Full;
            break;
        case PowerMode::LowPower:
            if (soc_ > cfg::SOC_LOW_POWER + 0.03f) mode_ = PowerMode::SenseOnly;
            break;
    }
}

// ------------------------------------------------------------------ tide
void TideTable::set(const MsgTide& t) { t_ = t; if (t_.n > 8) t_.n = 8; }

bool TideTable::bracket(uint32_t utc, int* i) const {
    for (int k = 0; k + 1 < t_.n; k++)
        if (utc >= t_.ev[k].utc && utc < t_.ev[k + 1].utc) { *i = k; return true; }
    return false;
}

bool TideTable::known(uint32_t utc) const { int i; return bracket(utc, &i); }

float TideTable::heightCm(uint32_t utc) const {
    int i;
    if (!bracket(utc, &i)) return 0;
    const TideEvent &a = t_.ev[i], &b = t_.ev[i + 1];
    float f = float(utc - a.utc) / float(b.utc - a.utc);
    return a.height_cm + (b.height_cm - a.height_cm) * (1 - cosf(kPi * f)) * 0.5f;
}

uint8_t TideTable::phase(uint32_t utc) const {
    int i;
    if (!bracket(utc, &i)) return 0;
    if (utc - t_.ev[i].utc < 1800 || t_.ev[i + 1].utc - utc < 1800) return 3;
    return t_.ev[i + 1].height_cm > t_.ev[i].height_cm ? 1 : 2;
}

bool TideTable::patrolWindow(uint32_t utc) const {
    int i;
    if (!bracket(utc, &i)) return false;
    float mid = 0.5f * (t_.ev[i].height_cm + t_.ev[i + 1].height_cm);
    return heightCm(utc) >= mid;
}

}  // namespace ms60
