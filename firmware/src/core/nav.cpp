#include "nav.h"

namespace ms60 {

// ------------------------------------------------------------------ heading
void HeadingEstimator::update(const ImuSample& imu, const GnssFix& fix, float motorW, float dt) {
    if (!imu.valid) return;
    // Deviation interpolated between the three calibration loads.
    float w = clampf(motorW, 0, 8);
    float dev = w < 2.3f ? dev_.offsetDeg[0] + (dev_.offsetDeg[1] - dev_.offsetDeg[0]) * (w / 2.3f)
                         : dev_.offsetDeg[1] + (dev_.offsetDeg[2] - dev_.offsetDeg[1]) * ((w - 2.3f) / 5.7f);
    float mag = wrap360(imu.mag_heading_deg + dev);
    if (!init_) { h_ = mag; init_ = true; return; }
    h_ = wrap360(h_ + imu.yaw_rate_dps * dt);
    h_ = wrap360(h_ + wrap180(mag - h_) * clampf(dt / 1.5f, 0, 1));          // compass, tau 1.5 s
    if (fix.valid && fix.sog_ms > cfg::GNSS_COURSE_MIN_MS)
        h_ = wrap360(h_ + wrap180(fix.cog_deg - h_) * clampf(dt / 8.0f, 0, 1));  // GNSS course, tau 8 s
}

float HeadingController::update(float want, float have, float rate, float dt) {
    float err = wrap180(want - have);
    float d = dt > 0 ? wrap180(err - lastErr_) / dt : 0;
    lastErr_ = err;
    if (fabsf(err) < 30) i_ = clampf(i_ + err * dt, -60, 60);  // integrate only near target
    float rateCmd = clampf(cfg::HEADING_KP * err + cfg::HEADING_KI * i_ + cfg::HEADING_KD * d,
                           -cfg::MAX_TURN_RATE_DPS, cfg::MAX_TURN_RATE_DPS);
    float diff = 0.03f * rateCmd + cfg::RATE_KP * (rateCmd - rate);
    return clampf(diff, -3.0f, 3.0f);
}

// ------------------------------------------------------------------ speed
float SpeedModel::thrustN(float w) {
    // Fitted to the dossier: 0.25 N per side at 1.15 W forward; 0.67 N at 3 W reverse.
    if (w >= 0) return 0.228f * powf(w, 2.0f / 3.0f);
    return -0.322f * powf(-w, 2.0f / 3.0f);
}

void SpeedModel::update(float pw, float sw, const GnssFix& fix, float dt) {
    const float m = 7.5f;    // 6.66 kg + ~12 % surge added mass
    const float k = 3.125f;  // 0.50 N total drag at 0.40 m/s
    float T = thrustN(pw) + thrustN(sw);
    v_ += (T - k * v_ * fabsf(v_)) / m * dt;
    if (fix.valid && fix.hdop < cfg::HDOP_SLOW && fix.sats >= cfg::MIN_SATS && fix.sog_ms > 0.05f) {
        float sog = v_ >= 0 ? fix.sog_ms : -fix.sog_ms;
        v_ += (sog - v_) * clampf(dt / 3.0f, 0, 1);
    }
}

// ------------------------------------------------------------------ GNSS rules
float gnssSpeedCap(const GnssFix& f) {
    if (!f.valid || f.hdop > cfg::HDOP_HOLD) return -1;
    if (f.hdop > cfg::HDOP_SLOW || f.sats < cfg::MIN_SATS) return cfg::SLOW_SPEED_MS;
    return cfg::CRUISE_SPEED_MS;
}

// ------------------------------------------------------------------ navigator
Vec2 Navigator::waypointLocal(const Waypoint& w) const {
    return frame_->toLocal(fromE7(w.lat_e7), fromE7(w.lon_e7));
}

void Navigator::advance() {
    if (!route_) return;
    uint16_t n = route_->hdr.count;
    if (route_->hdr.loop) { idx_ = uint16_t((idx_ + 1) % n); return; }
    // Out and back: walk the list forwards then backwards.
    if (!reverse_) {
        if (idx_ + 1 < n) idx_++; else { reverse_ = true; if (idx_ > 0) idx_--; }
    } else {
        if (idx_ > 0) idx_--; else { reverse_ = false; if (n > 1) idx_++; }
    }
}

void Navigator::joinNearest(Vec2 p) {
    if (!route_ || !route_->hdr.count) return;
    uint16_t n = route_->hdr.count, best = 0;
    float bestD = 1e9f;
    for (uint16_t i = 0; i < n; i++) {
        uint16_t prev = i ? i - 1 : (route_->hdr.loop ? n - 1 : 0);
        Vec2 a = waypointLocal(route_->wp[prev]), b = waypointLocal(route_->wp[i]);
        float xt, t;
        trackGeometry(a, b, p, &xt, &t);
        float d = t < 0 ? norm(p - a) : (t > 1 ? norm(p - b) : fabsf(xt));
        if (d < bestD) { bestD = d; best = i; }
    }
    idx_ = best;
    reverse_ = false;
}

void Navigator::updatePosition(const GnssFix& fix, float hdg, float v, uint32_t now, float dt) {
    hdop_ = fix.valid ? fix.hdop : 99;
    bool usable = fix.valid && fix.hdop <= cfg::HDOP_HOLD && frame_ && frame_->hasOrigin();
    if (usable) {
        pos_ = frame_->toLocal(fix.lat_deg, fix.lon_deg);
        lastGoodFixMs_ = now;
        posValid_ = true;
        lost_ = false;
        poor_ = fix.hdop > cfg::HDOP_SLOW || fix.sats < cfg::MIN_SATS;
        return;
    }
    lost_ = true;
    poor_ = true;
    // Dead reckoning (fault table: max 30 s, then stop).
    pos_ = pos_ + fromBearing(hdg, v * dt);
    posValid_ = posValid_ && (now - lastGoodFixMs_ < cfg::DEAD_RECKON_MAX_MS);
}

Guidance Navigator::goTo(Vec2 target, float speed, float radius) {
    Guidance g;
    Vec2 d = target - pos_;
    g.headingDeg = bearingOf(d);
    g.speedMs = speed;
    float dist = norm(d);
    if (dist < radius) { g.arrived = true; g.speedMs = 0; }
    else if (dist < 2.0f) g.speedMs = fminf(speed, 0.05f + 0.15f * dist);  // slow in
    if (!posValid_) { g.hold = true; g.speedMs = 0; }
    return g;
}

Guidance Navigator::follow(uint32_t) {
    Guidance g;
    if (!route_ || !route_->hdr.count || !frame_) { g.hold = true; return g; }
    uint16_t n = route_->hdr.count;
    uint16_t prev;
    if (route_->hdr.loop) prev = idx_ ? idx_ - 1 : n - 1;
    else prev = reverse_ ? (idx_ + 1 < n ? idx_ + 1 : idx_) : (idx_ ? idx_ - 1 : 0);
    const Waypoint& w = route_->wp[idx_];
    Vec2 a = waypointLocal(route_->wp[prev]), b = waypointLocal(w);
    float t;
    trackGeometry(a, b, pos_, &xtrack_, &t);
    Vec2 ab = b - a;
    float L = norm(ab);
    // Line-of-sight: aim at a point LOOKAHEAD metres further along the leg.
    Vec2 target = b;
    if (L > 0.01f) {
        float along = clampf(t * L + cfg::LOOKAHEAD_M, 0, L);
        target = a + ab * (along / L);
    }
    g.headingDeg = bearingOf(target - pos_);
    g.speedMs = w.speed_cms ? w.speed_cms / 100.0f : cfg::CRUISE_SPEED_MS;
    if (w.flags & WP_SENSITIVE) g.speedMs = fminf(g.speedMs, cfg::SLOW_SPEED_MS);
    // Outside the +-3 m corridor: slow down and steer straight back (FW-11).
    // Far off the route (joining it, or coming back from a verify) is a
    // transit at normal speed.
    if (fabsf(xtrack_) > cfg::CORRIDOR_M && fabsf(xtrack_) < 4 * cfg::CORRIDOR_M)
        g.speedMs = fminf(g.speedMs, cfg::SLOW_SPEED_MS);
    float dist = norm(b - pos_);
    if (dist < cfg::WAYPOINT_RADIUS_M || (t > 1.0f && fabsf(xtrack_) < cfg::CORRIDOR_M)) g.arrived = true;
    if (!posValid_) { g.hold = true; g.speedMs = 0; }
    return g;
}

}  // namespace ms60
