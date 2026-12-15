// Heading estimation and control (FW-12), position and speed estimation with
// short dead reckoning, and route following with GNSS quality rules (FW-11).
#pragma once
#include <stdint.h>
#include "../hal/hal.h"
#include "config.h"
#include "geo.h"
#include "route.h"

namespace ms60 {

// Gyro + compass complementary filter; GNSS course blended in above
// 0.15 m/s (FW-12). The compass is corrected by a deviation table measured
// at three motor loads (idle, cruise, full), interpolated on motor power.
class HeadingEstimator {
public:
    struct Deviation { float offsetDeg[3] = {0, 0, 0}; };  // at 0, 2.3, 8 W total
    void setDeviation(const Deviation& d) { dev_ = d; }
    void update(const ImuSample& imu, const GnssFix& fix, float motorW, float dt);
    float heading() const { return h_; }
    bool valid() const { return init_; }

private:
    Deviation dev_;
    float h_ = 0;
    bool init_ = false;
};

// Heading PID -> commanded turn rate (capped at 30 deg/s) -> rate P loop ->
// differential power. Positive output = more power on port (turns to stbd).
class HeadingController {
public:
    float update(float want, float have, float yawRateDps, float dt);
    void reset() { i_ = 0; lastErr_ = 0; }
private:
    float i_ = 0, lastErr_ = 0;
};

// First-order hull model: m dv/dt = T - k v|v|. Gives speed through water for
// dead reckoning and for timing the 0.5 m reverse, corrected by GNSS SOG.
class SpeedModel {
public:
    void update(float portW, float stbdW, const GnssFix& fix, float dt);
    float speed() const { return v_; }
    static float thrustN(float watts);  // signed
private:
    float v_ = 0;
};

struct Guidance {
    float headingDeg = 0;
    float speedMs = 0;
    bool  arrived = false;   // reached the active waypoint this tick
    bool  hold = false;      // stop: GNSS too poor or DR expired
};

class Navigator {
public:
    void setRoute(const Route* r) { route_ = r; idx_ = 0; reverse_ = false; }
    const Route* route() const { return route_; }
    void setFrame(const LocalFrame* f) { frame_ = f; }
    // Joins a new route at the waypoint whose leg is nearest the boat.
    void joinNearest(Vec2 pos);
    void setIndex(uint16_t i) { idx_ = i; }
    uint16_t index() const { return idx_; }
    void advance();

    // Position estimate: GNSS when good, otherwise dead reckoning for up to
    // 30 s. Call every tick.
    void updatePosition(const GnssFix& fix, float headingDeg, float speedMs, uint32_t now, float dt);
    Vec2 position() const { return pos_; }
    bool positionValid() const { return posValid_; }
    bool gnssPoor() const { return poor_; }
    bool gnssLost() const { return lost_; }
    float hdop() const { return hdop_; }

    // Line-of-sight guidance along the active leg.
    Guidance follow(uint32_t now);
    // Guidance straight to an arbitrary point.
    Guidance goTo(Vec2 target, float speed, float arriveRadius);
    Vec2 waypointLocal(const Waypoint& w) const;
    float crossTrack() const { return xtrack_; }

private:
    const Route* route_ = nullptr;
    const LocalFrame* frame_ = nullptr;
    uint16_t idx_ = 0;
    bool reverse_ = false;   // out-and-back routes: walking back
    Vec2 pos_;
    bool posValid_ = false, poor_ = false, lost_ = true;
    float hdop_ = 99;
    uint32_t lastGoodFixMs_ = 0;
    float xtrack_ = 0;
};

float gnssSpeedCap(const GnssFix& f);  // FW-11: <0 means hold

}  // namespace ms60
