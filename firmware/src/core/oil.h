// Oil-versus-algae optics (FW-1 to FW-5) and slick drift (FW-24).
#pragma once
#include <stdint.h>
#include "../hal/hal.h"
#include "config.h"
#include "geo.h"
#include "protocol.h"

namespace ms60 {

struct OilReading {           // one 1 s window of ~10 dark-subtracted pulses
    bool  valid = false;
    float blue = 0;           // mean of 415 + 445, normalised to 16 cm hood height
    float blue445 = 0;
    float red = 0;            // 680 nm
    float ratio = 0;          // red / blue
    OilStatus cls = OilStatus::Clean;
    uint32_t ms = 0;
};

// Hood window height above water from the static geometry plus pitch and
// heel. The window is at X 573, 312 mm ahead of the CG.
float hoodHeight(float pitchDeg, float rollDeg, float waterlineShiftM = 0);

class OilSensor {
public:
    void begin(Board* b);
    // Call as often as possible (>= 200 Hz): runs the 10 Hz pulse sequence.
    // Gating (FW-2) uses the latest attitude.
    void tick(uint32_t now, float rollDeg, float pitchDeg);
    // Returns true when a new 1 s reading is ready.
    bool take(OilReading* r);
    void setEnabled(bool on);

    // FW-3: clean-window drift.
    bool windowDirty() const { return dirty_; }
    float baselineBlue() const { return baseBlue_; }
    float baselineRed() const { return baseRed_; }

    // Test hook: classify a reading against the current baseline.
    OilStatus classify(float blue, float red) const;

private:
    void finishWindow(uint32_t now);
    void learnBaseline(const OilReading& r, uint32_t now);

    Board* b_ = nullptr;
    bool enabled_ = true;
    enum class Ph : uint8_t { Idle, Dark, On } ph_ = Ph::Idle;
    uint32_t cycleStart_ = 0;
    OpticRaw dark_;
    float sumBlue_ = 0, sumB445_ = 0, sumRed_ = 0;
    uint8_t nGood_ = 0, nTotal_ = 0;
    uint32_t windowStart_ = 0;
    float gateRoll_ = 0, gatePitch_ = 0;
    OilReading out_;
    bool ready_ = false;

    // Baseline: rolling median of clean readings, one sample a minute.
    static constexpr int NB = 31;
    float histBlue_[NB] = {0}, histRed_[NB] = {0};
    int nHist_ = 0, headHist_ = 0;
    uint32_t lastHistMs_ = 0;
    float baseBlue_ = 0, baseRed_ = 0;     // live median
    float refBlue_ = 0;                    // commissioning reference
    uint32_t driftSince_ = 0;
    bool dirty_ = false;
};

// Three-level alert logic (FW-4) and verification bookkeeping.
class OilAlertLogic {
public:
    struct Decision { bool raise = false; OilStatus status = OilStatus::Clean; uint8_t confidence = 0; };
    // Feed a classified reading at the boat's position. Returns what to report.
    Decision feed(const OilReading& r, Vec2 pos, uint32_t now);
    uint8_t consecutive() const { return consec_; }
    void reset() { consec_ = 0; }

private:
    uint8_t consec_ = 0;
    // Earlier suspected detections, for the "repeat on the next pass" rule.
    struct Past { Vec2 p; uint32_t ms; };
    Past past_[8];
    int nPast_ = 0;
    uint32_t lastRaiseMs_ = 0;
    OilStatus lastRaised_ = OilStatus::Clean;
};

// FW-24 drift: least-squares velocity of 3+ detections spanning >= 30 min.
class DriftEstimator {
public:
    void add(Vec2 p, uint32_t ms);
    bool estimate(float* dirDeg, float* speedMs) const;
    void clear() { n_ = 0; }
    uint8_t count() const { return n_; }
private:
    static constexpr int N = 16;
    Vec2 p_[N];
    uint32_t t_[N];
    uint8_t n_ = 0;
};

}  // namespace ms60
