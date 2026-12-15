// Ping scheduling (FW-9), forward-sonar hazard logic (FW-6, FW-7), depth
// keeping, ultrasonic shield and the fading obstacle memory (FW-8).
#pragma once
#include <stdint.h>
#include "../hal/hal.h"
#include "config.h"
#include "geo.h"

namespace ms60 {

// --------------------------------------------------------------- echo detection
// Used by the ESP32 sonar driver on the TUSS4470 envelope samples; kept here
// so it can be unit-tested on the desktop.
uint8_t detectEchoes(const uint16_t* env, size_t n, float sampleHz, float soundSpeed,
                     float blindM, float maxM, uint16_t noiseFloor, Echo* out, uint8_t maxOut);

// --------------------------------------------------------------- geometry of the FLS
struct FlsGate {
    float bedRangeM;     // where the lower beam edge meets the bed
    float surfRangeM;    // where the upper beam edge meets the surface
    float usableM;       // 85 % of the shorter one, capped to the 4 m gate
};
FlsGate flsGate(float waterDepthM, float pitchDeg);

// Speed cap from the water depth under the bow (FW-6 table).
// Returns < 0 for "stop and reverse out".
float depthSpeedCap(float waterDepthM);

// --------------------------------------------------------------- obstacle memory
class ObstacleGrid {
public:
    void reset(Vec2 centre);
    void recentre(Vec2 boat);                     // scrolls when the boat moves 2 m
    void mark(Vec2 p, uint32_t nowMs);
    // Confidence 0..1 (fades linearly to 0 over 10 min) of the strongest
    // obstacle in a corridor of half-width w from p along bearing for len.
    float corridor(Vec2 p, float bearingDeg, float len, float halfW, uint32_t nowMs) const;
    // Picks the free heading closest to `want` (degrees), searching up to
    // +-120 deg. Returns false if every candidate is blocked.
    bool bestHeading(Vec2 p, float want, float len, float halfW, uint32_t nowMs, float* out) const;
    int  occupied(uint32_t nowMs) const;

private:
    bool cell(Vec2 p, int* ix, int* iy) const;
    uint16_t stamp_[cfg::GRID_CELLS][cfg::GRID_CELLS];  // seconds since boot (wraps 18 h) + 1
    Vec2 centre_;
};

// --------------------------------------------------------------- scheduler
struct SonarState {
    // forward sonar
    float    hazardRangeM = -1;    // confirmed hazard (2 pings), < 0 none
    float    nearestEchoM = -1;
    uint8_t  hazardHits = 0;
    float    lastHitRangeM = -1;
    uint32_t lastFlsMs = 0;
    uint8_t  flsTimeouts = 0;
    bool     flsValid = true;
    // depth sonar
    float    waterDepthM = -1;     // < 0 unknown
    bool     depthSeen = false;    // a depth ping has completed since boot
    bool     depthNoEcho = false;  // FW-7
    uint32_t lastDepthMs = 0;
    uint8_t  depthTimeouts = 0;
    bool     depthValid = true;
    // ultrasonics
    float    ultraM[NUM_ULTRASONICS];
    uint32_t ultraMs[NUM_ULTRASONICS];
    uint8_t  ultraTimeouts[NUM_ULTRASONICS];
    bool     ultraValid = true;
    float    hoodHeightM = 0.16f;
};

class PingScheduler {
public:
    void begin(Board* b);
    // travelDir: +1 forward, -1 reverse, 0 stopped. pos/heading place hits in
    // the obstacle grid.
    // pitchDeg: wave-averaged trim (bed geometry); pitchNowDeg: latest IMU pitch
    // (surface and bed returns, which move with every wave).
    void tick(uint32_t now, int travelDir, float pitchDeg, float pitchNowDeg, Vec2 pos, float headingDeg,
              ObstacleGrid* grid);
    const SonarState& state() const { return s_; }
    void clearHazard() { s_.hazardRangeM = -1; s_.hazardHits = 0; }
    // Nearest above-water return in the travel direction (for slow
    // ultrasonic-only running and reverse safety).
    float ultraClearance(int travelDir, uint32_t now) const;

private:
    enum class Active : uint8_t { None, Fls, Depth, Ultra };
    void startNext(uint32_t now, int travelDir);
    void finishFls(const PingResult& r, float pitchDeg, float pitchNowDeg, Vec2 pos, float hdg, ObstacleGrid* g, uint32_t now);
    void finishDepth(const PingResult& r);
    void finishUltra(uint8_t i, const PingResult& r, Vec2 pos, float hdg, ObstacleGrid* g, uint32_t now);

    Board* b_ = nullptr;
    SonarState s_;
    Active active_ = Active::None;
    uint8_t activeIdx_ = 0;
    uint32_t startedMs_ = 0;
    uint8_t ultraCursor_ = 0;
};

// Mount bearing (deg, relative to the bow) and position of each ultrasonic.
float ultraMountBearing(uint8_t i);

}  // namespace ms60
