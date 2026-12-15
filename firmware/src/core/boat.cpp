#include "boat.h"

#include <stdio.h>
#include <string.h>

namespace ms60 {

const char* Boat::modeName(BoatMode m) {
    switch (m) {
        case BoatMode::Boot: return "BOOT";
        case BoatMode::Parked: return "PARKED";
        case BoatMode::Patrol: return "PATROL";
        case BoatMode::Verify: return "VERIFY";
        case BoatMode::Avoid: return "AVOID";
        case BoatMode::Returning: return "RETURNING";
        case BoatMode::Hold: return "HOLD";
        case BoatMode::LowPower: return "LOW_POWER";
        case BoatMode::Capsized: return "CAPSIZED";
        case BoatMode::LeakSos: return "LEAK_SOS";
        case BoatMode::Stuck: return "STUCK";
        case BoatMode::Rendezvous: return "RENDEZVOUS";
        case BoatMode::GoTo: return "GOTO";
    }
    return "?";
}

// =================================================================== setup
void Boat::begin(Board* b, uint8_t netId) {
    b_ = b;
    mesh_.begin(b, netId, this);
    pings_.begin(b);
    prop_.begin(b);
    oil_.begin(b);
    energy_.begin(b);
    alerts_.begin(b);
    HeadingEstimator::Deviation dev;
    if (b->storeLoad("compass_dev", &dev, sizeof dev) == sizeof dev) headingEst_.setDeviation(dev);
    b->storeLoad("stoptbl", stopTable_, sizeof stopTable_);
    loadRoutes();
    nav_.setFrame(&frame_);
    if (routes_[active_].valid()) {
        frame_.setOrigin(fromE7(routes_[active_].wp[0].lat_e7), fromE7(routes_[active_].wp[0].lon_e7));
        nav_.setRoute(&routes_[active_]);
    }
    b->setPropulsionRail(true);
    b->setSensorRail(true);
    BayEnv e = b->bay();
    if (e.valid) bay_.setReference(e);
    uint32_t now = b->millis();
    lastCtrl_ = lastNav_ = lastSlow_ = now;
    lastStatus_ = now - cfg::HEARTBEAT_MS + 5000;  // first heartbeat 5 s after boot
    b->log("MS-60 node %u up, route v%u (%u wp), %u queued alerts", b->nodeId(),
           routes_[active_].hdr.version, routes_[active_].hdr.count, alerts_.pending());
    setMode(BoatMode::Parked, "boot");
}

void Boat::loadRoutes() {
    uint8_t sel = 0;
    b_->storeLoad("route_sel", &sel, 1);
    active_ = sel & 1;
    const char* keys[2] = {"route_a", "route_b"};
    for (int i = 0; i < 2; i++)
        if (!b_->storeLoad(keys[i], &routes_[i], sizeof(Route))) routes_[i] = Route{};
    if (!routes_[active_].valid() && routes_[active_ ^ 1].valid()) active_ ^= 1;
}

void Boat::saveRoute(uint8_t slot) {
    const char* keys[2] = {"route_a", "route_b"};
    b_->storeSave(keys[slot], &routes_[slot], sizeof(Route));
}

void Boat::setMode(BoatMode m, const char* why) {
    if (m == mode_) return;
    b_->log("[%lu] mode %s -> %s (%s)", (unsigned long)b_->millis(), modeName(mode_), modeName(m), why);
    mode_ = m;
    headingCtl_.reset();
    if (m == BoatMode::Returning || m == BoatMode::Rendezvous) retPlanned_ = false;
}

uint32_t Boat::utcNow() const {
    if (!utcBase_) return 0;
    return utcBase_ + (b_->millis() - utcBaseMs_) / 1000;
}

void Boat::fillPos(int32_t* lat, int32_t* lon) const {
    double la = 0, lo = 0;
    if (frame_.hasOrigin()) frame_.toGeo(nav_.position(), &la, &lo);
    *lat = toE7(la);
    *lon = toE7(lo);
}

int Boat::nearestPark(uint8_t need) const {
    const Route& r = routes_[active_];
    int best = -1;
    float bestD = 1e9f;
    for (int i = 0; i < r.hdr.park_count; i++) {
        if ((r.park[i].flags & need) != need) continue;
        float d = norm(nav_.waypointLocal(r.park[i]) - nav_.position());
        if (d < bestD) { bestD = d; best = i; }
    }
    return best;
}

// =================================================================== main loop
void Boat::loop() {
    uint32_t now = b_->millis();
    // Fast, non-blocking work every pass.
    oil_.tick(now, imu_.roll_deg, imu_.pitch_deg);
    int dir = speedModel_.speed() > 0.02f ? 1 : (speedModel_.speed() < -0.02f ? -1 : 0);
    if (mode_ != BoatMode::LowPower)
        pings_.tick(now, dir, pitchLP_, imu_.pitch_deg, nav_.position(), headingEst_.heading(), &grid_);
    mesh_.tick(now);

    if (now - lastCtrl_ >= cfg::CONTROL_PERIOD_MS) {
        float dt = (now - lastCtrl_) / 1000.0f;
        lastCtrl_ = now;
        controlStep(now, dt);
    }
    if (now - lastSlow_ >= cfg::SLOW_PERIOD_MS) {
        lastSlow_ = now;
        slowStep(now);
    }
}

// =================================================================== control (50 Hz)
void Boat::controlStep(uint32_t now, float dt) {
    imu_ = b_->imu();
    fix_ = b_->gnss();
    // Low-passed trim for the sonar gate geometry (wave pitch averages out).
    if (imu_.valid) pitchLP_ += (imu_.pitch_deg - pitchLP_) * clampf(dt / 2.0f, 0, 1);
    if (fix_.valid && fix_.utc) { utcBase_ = fix_.utc; utcBaseMs_ = now; }
    if (!frame_.hasOrigin() && fix_.valid) {
        frame_.setOrigin(fix_.lat_deg, fix_.lon_deg);
        grid_.reset(Vec2{});
    }
    headingEst_.update(imu_, fix_, prop_.totalW(), dt);
    speedModel_.update(prop_.appliedW(Side::Port), prop_.appliedW(Side::Stbd), fix_, dt);
    nav_.updatePosition(fix_, headingEst_.heading(), speedModel_.speed(), now, dt);
    grid_.recentre(nav_.position());

    // ---- highest priority: flooding (FW-25)
    if (bay_.leak() || bay_.humidityJump()) {
        if (mode_ != BoatMode::LeakSos) {
            setMode(BoatMode::LeakSos, bay_.leak() ? "leak probe" : "humidity jump");
            b_->armBeacon();
            sosSent_ = 0;
            lastSosMs_ = now - 20000;
        }
        prop_.stop();
        prop_.tick(now, dt);
        return;
    }

    // ---- capsize (FW-15)
    capsize_.update(imu_, now);
    if (capsize_.justCapsized()) { setMode(BoatMode::Capsized, "inverted > 2 s"); sendEvent(EventCode::Capsized); }
    if (capsize_.motorsInhibited()) {
        if (capsize_.kickSide() >= 0) prop_.kick(Side(capsize_.kickSide()), cfg::MAX_THRUST_W_PER_SIDE);
        else prop_.stop();
        prop_.tick(now, dt);
        wasCapsized_ = true;
        return;
    }
    if (capsize_.justRighted() || (wasCapsized_ && mode_ == BoatMode::Capsized)) {
        wasCapsized_ = false;
        sendEvent(EventCode::Righted, capsize_.kicks());
        prop_.softStart(now);  // 5 s ramp
        setMode(BoatMode::Parked, "righted");
    }

    // ---- energy gates (FW-18)
    PowerMode pm = energy_.mode();
    if (pm == PowerMode::LowPower && mode_ != BoatMode::LowPower) {
        setMode(BoatMode::LowPower, "SoC < 25 %");
        b_->setSensorRail(false);
        b_->setPropulsionRail(false);
        oil_.setEnabled(false);
    } else if (mode_ == BoatMode::LowPower && pm != PowerMode::LowPower) {
        b_->setSensorRail(true);
        b_->setPropulsionRail(true);
        oil_.setEnabled(true);
        setMode(BoatMode::Parked, "power recovered");
    }
    prop_.setCapW(energy_.propulsionAllowed() ? cfg::MAX_THRUST_W_PER_SIDE : 0);

    // ---- mode machine
    float hdg = headingEst_.heading(), spd = 0;
    switch (mode_) {
        case BoatMode::Patrol:
            runPatrol(now, &hdg, &spd);
            break;
        case BoatMode::Verify:
            // Hold and verify after an own detection starts with a real stop:
            // brake, instead of coasting off a small slick. (A neighbour's
            // confirmation (FW-23) keeps the original slow-in arrival.)
            if (verPh_ == VerPh::Hold && !verBraked_ && !goToVerify_) {
                float v = speedModel_.speed();
                if (v > 0.2f && now - verStart_ < 1200) {   // release early: the estimate lags the hull
                    prop_.brake(now, true);
                    prop_.tick(now, dt);
                    return;
                }
                verBraked_ = true;
                prop_.stop();
            }
            runVerify(now, &hdg, &spd);
            break;
        case BoatMode::Avoid:
            runAvoid(now, dt);
            prop_.tick(now, dt);
            return;
        case BoatMode::Stuck:
            runStuck(now, dt);
            prop_.tick(now, dt);
            return;
        case BoatMode::Returning:
        case BoatMode::Rendezvous: {
            bool shelter = windMs_ > cfg::WIND_PARK_MS;
            int p = nearestPark(shelter ? WP_SHELTER : 0);
            if (p < 0) p = nearestPark(0);
            if (p < 0) { setMode(BoatMode::Parked, "no park point"); break; }
            if (runReturn(p, &hdg, &spd))
                setMode(mode_ == BoatMode::Rendezvous ? BoatMode::Hold : BoatMode::Parked, "at park point");
            break;
        }
        case BoatMode::GoTo:
            if (runVias(&hdg, &spd)) break;
            if (runGoTo(goToTarget_, cfg::CRUISE_SPEED_MS, 1.5f, &hdg, &spd)) startVerify(now, BoatMode::Patrol);
            break;
        case BoatMode::Parked:
        case BoatMode::Hold:
            // FW-13: keep the bow into a known wind with at most 0.5 W.
            if (windMs_ > 1.0f && energy_.propulsionAllowed()) {
                float err = wrap180(windFromDeg_ - headingEst_.heading());
                if (fabsf(err) > 20) {
                    float diff = headingCtl_.update(windFromDeg_, headingEst_.heading(), imu_.yaw_rate_dps, dt);
                    prop_.setCapW(0.5f);
                    prop_.drive(0, clampf(diff, -1, 1));
                    prop_.tick(now, dt);
                    return;
                }
            }
            prop_.stop();
            prop_.tick(now, dt);
            return;
        default:
            prop_.stop();
            prop_.tick(now, dt);
            return;
    }
    drive(hdg, spd, dt, now);
}

// Applies every speed rule, triggers avoidance, and drives the thrusters.
void Boat::drive(float hdgWant, float spdWant, float dt, uint32_t now) {
    if (spdWant > 0 && !safetyCaps(now, hdgWant, &spdWant)) return;  // avoidance started
    if (spdWant <= 0.001f) {
        prop_.stop();
        prop_.tick(now, dt);
        return;
    }
    // FW-8 obstacle memory: steer round remembered obstacles.
    float halfW = 0.085f + cfg::SIDE_CLEAR_BASE_M + spdWant * cfg::SIDE_CLEAR_TIME_S * 0.25f;
    const float lookM = 2.5f;  // beyond the forward sonar's 1.6 m usable range
    if (grid_.corridor(nav_.position(), hdgWant, lookM, halfW, now) > 0.3f) {
        // Keep the last chosen way round for a few seconds (no flip-flopping
        // between left and right of the same obstacle).
        float alt;
        if (now - steerMs_ < 4000 && grid_.corridor(nav_.position(), steerHdg_, lookM, halfW, now) < 0.2f &&
            fabsf(wrap180(steerHdg_ - hdgWant)) < 100) {
            hdgWant = steerHdg_;
        } else if (grid_.bestHeading(nav_.position(), hdgWant, lookM, halfW, now, &alt)) {
            hdgWant = steerHdg_ = alt;
            steerMs_ = now;
        }
    }
    float diff = headingCtl_.update(hdgWant, headingEst_.heading(), imu_.yaw_rate_dps, dt);
    // Feed-forward power for the wanted speed (drag ~ v^3), corrected by the
    // speed estimate; turn in place first if far off heading.
    float ff = cfg::W_PER_SIDE_AT_CRUISE * powf(spdWant / cfg::CRUISE_SPEED_MS, 3);
    float corr = 1 + 1.5f * (spdWant - speedModel_.speed()) / cfg::CRUISE_SPEED_MS;
    float base = clampf(ff * clampf(corr, 0.5f, 2.0f), 0, cfg::MAX_THRUST_W_PER_SIDE);
    float herr = fabsf(wrap180(hdgWant - headingEst_.heading()));
    if (herr > 60) base = 0;            // pivot on the spot
    else if (herr > 25) base *= 0.5f;
    // FW-20: sensitive zone or water under 30 cm: at most 1 W per side.
    const SonarState& s = pings_.state();
    bool sensitive = (s.waterDepthM > 0 && s.waterDepthM < cfg::SENSITIVE_DEPTH_M);
    if (mode_ == BoatMode::Patrol && nav_.route() && nav_.route()->hdr.count)
        sensitive |= (nav_.route()->wp[nav_.index()].flags & WP_SENSITIVE) != 0;
    if (sensitive) {
        prop_.setCapW(fminf(energy_.propulsionAllowed() ? cfg::MAX_THRUST_W_PER_SIDE : 0, cfg::SENSITIVE_MAX_W));
        diff = clampf(diff, -cfg::SENSITIVE_MAX_W, cfg::SENSITIVE_MAX_W);
    }
    if (prop_.limping()) prop_.driveLimp(base, wrap180(hdgWant - headingEst_.heading()));
    else prop_.drive(base, diff);
    prop_.tick(now, dt);
}

// Returns false when it started an avoidance manoeuvre.
bool Boat::safetyCaps(uint32_t now, float, float* spd) {
    const SonarState& s = pings_.state();
    // FW-11 GNSS quality
    if (nav_.gnssLost() && !nav_.positionValid()) { *spd = 0; return true; }
    if (nav_.gnssPoor() || nav_.hdop() > cfg::HDOP_SLOW) *spd = fminf(*spd, cfg::SLOW_SPEED_MS);
    if (!nav_.gnssLost() && nav_.hdop() > cfg::HDOP_HOLD) { *spd = 0; return true; }

    // FW-6 / FW-7 depth rules
    if (s.depthValid) {
        if (s.depthNoEcho) { startAvoid(now, "no depth echo (FW-7)"); return false; }
        float cap = depthSpeedCap(s.waterDepthM);
        if (cap < 0) { startAvoid(now, "depth < 12 cm"); return false; }
        *spd = fminf(*spd, cap);
    }
    // FW-6 forward-sonar hazard, confirmed by 2 pings
    if (s.flsValid && s.hazardRangeM > 0) {
        char why[40];
        snprintf(why, sizeof why, "sonar hazard at %.2f m", s.hazardRangeM);
        startAvoid(now, why);
        return false;
    }
    // Above-water obstacles from the ultrasonics
    float uc = pings_.ultraClearance(1, now);
    if (uc < cfg::ULTRA_STOP_M) { startAvoid(now, "ultrasonic obstacle"); return false; }
    // Fault table: sonar invalid -> 0.15 m/s on ultrasonics; both failed = stop
    if (!s.flsValid || !s.depthValid) {
        if (!s.ultraValid) { *spd = 0; return true; }
        *spd = fminf(*spd, cfg::SLOW_SPEED_MS);
    }
    return true;
}

// ------------------------------------------------------------------ avoid
void Boat::startAvoid(uint32_t now, const char* why) {
    if (mode_ != BoatMode::Avoid) avoidResume_ = mode_;
    // Repeated hazards in quick succession count towards "stuck".
    if (now - lastAvoidMs_ < 30000) avoidRepeats_++; else avoidRepeats_ = 0;
    lastAvoidMs_ = now;
    hazardPos_ = nav_.position();
    hazardSpeed_ = speedModel_.speed();
    hazardDepth_ = pings_.state().waterDepthM;
    hazardTravel_ = 0;
    hazardStops_++;
    avoidPh_ = AvoidPh::Brake;
    avoidStart_ = now;
    avoidDist_ = 0;
    prop_.brake(now);
    // Put the hazard in the obstacle memory so the re-plan avoids it.
    float r = pings_.state().hazardRangeM > 0 ? pings_.state().hazardRangeM : 0.4f;
    grid_.mark(nav_.position() + fromBearing(headingEst_.heading(), r + 0.3f), now);
    pings_.clearHazard();
    if (avoidRepeats_ >= 4) {
        setMode(BoatMode::Stuck, "repeated hazards");
        stuckTries_ = 0;
        stuckPhaseStart_ = now;
        return;
    }
    setMode(BoatMode::Avoid, why);
}

void Boat::runAvoid(uint32_t now, float dt) {
    float v = speedModel_.speed();
    switch (avoidPh_) {
        case AvoidPh::Brake:
            // FW-6 stop distance budget: 0.45 s reaction + braking + 0.10 m margin.
            // FW-10: brake until stopped (or 2 s), then log the stop distance.
            hazardTravel_ += fmaxf(v, 0) * dt;
            if (fabsf(v) < 0.03f || now - avoidStart_ > 2000) {
                float stopDist = hazardTravel_;
                int band = hazardDepth_ < 0.15f ? 0 : hazardDepth_ < 0.20f ? 1 : hazardDepth_ < 0.30f ? 2 : 3;
                if (stopDist > stopTable_[band]) {
                    stopTable_[band] = stopDist;
                    b_->storeSave("stoptbl", stopTable_, sizeof stopTable_);
                }
                b_->log("  stop: %.2f m from %.2f m/s, depth %.2f m", stopDist, hazardSpeed_, hazardDepth_);
                avoidPh_ = AvoidPh::Reverse;
                avoidDist_ = 0;
                avoidStart_ = now;
            }
            break;
        case AvoidPh::Reverse:
            // Reverse 0.5 m (FW-6/7), unless something is close behind.
            avoidDist_ += fabsf(v) * dt;
            if (avoidDist_ >= cfg::REVERSE_DIST_M || now - avoidStart_ > 6000 ||
                pings_.ultraClearance(-1, now) < 0.3f) {
                prop_.brake(now, false);
                avoidPh_ = AvoidPh::Ping;
                avoidStart_ = now;
                return;
            }
            prop_.reverse(cfg::REVERSE_BRAKE_W);
            return;
        case AvoidPh::Ping: {
            // Stop the backward motion, then ping again before deciding (FW-7).
            if (v < -0.03f && now - avoidStart_ < 3000) { prop_.brake(avoidStart_, false); return; }
            prop_.stop();
            if (now - avoidStart_ < 600) return;
            const SonarState& s = pings_.state();
            if (s.depthNoEcho || (s.waterDepthM > 0 && s.waterDepthM < cfg::STOP_DEPTH_M)) {
                // Still too shallow here: back off again.
                if (now - avoidStart_ > 1500) { avoidPh_ = AvoidPh::Reverse; avoidDist_ = 0; avoidStart_ = now; }
                return;
            }
            // Re-plan: choose a free heading around the obstacle.
            float want = headingEst_.heading();
            if (avoidResume_ == BoatMode::Patrol) { Guidance g = nav_.follow(now); want = g.headingDeg; }
            float alt;
            if (grid_.bestHeading(nav_.position(), want, 2.5f, 0.45f, now, &alt)) {
                detourHdg_ = alt;
                detourLeft_ = 3.5f;
                avoidPh_ = AvoidPh::Detour;
                avoidStart_ = now;
            } else {
                setMode(BoatMode::Stuck, "no free heading");
                stuckTries_ = 0;
                stuckPhaseStart_ = now;
            }
            return;
        }
        case AvoidPh::Detour: {
            // Drive the detour slowly; normal safety rules apply.
            detourLeft_ -= fabsf(v) * dt;
            if (detourLeft_ <= 0 || now - avoidStart_ > 20000) {
                setMode(avoidResume_, "detour done");
                return;
            }
            drive(detourHdg_, cfg::SLOW_SPEED_MS, dt, now);
            return;
        }
    }
}

// ------------------------------------------------------------------ stuck
void Boat::runStuck(uint32_t now, float) {
    // Fault table: reverse, alternate turns, 3 tries, then hold and call.
    uint32_t t = now - stuckPhaseStart_;
    if (stuckTries_ >= cfg::STUCK_MAX_TRIES) {
        prop_.stop();
        if (!(faults_ & F_STUCK)) { faults_ |= F_STUCK; sendEvent(EventCode::Stuck, stuckTries_); }
        return;
    }
    if (t < 3000) prop_.reverse(cfg::REVERSE_BRAKE_W);
    else if (t < 5000) prop_.drive(0, (stuckTries_ & 1) ? -3.0f : 3.0f);  // pivot, alternating
    else if (t < 9000) {
        float near = pings_.state().nearestEchoM;
        if (near > 0 && near < 0.8f) prop_.stop(); else prop_.drive(1.5f, 0);
    }
    else {
        stuckTries_++;
        stuckPhaseStart_ = now;
        if (norm(nav_.position() - progressRef_) > 1.5f) {
            avoidRepeats_ = 0;
            stuckTries_ = 0;
            setMode(avoidResume_ == BoatMode::Avoid ? BoatMode::Patrol : avoidResume_, "unstuck");
        }
    }
}

// ------------------------------------------------------------------ patrol
void Boat::runPatrol(uint32_t now, float* hdg, float* spd) {
    if (!nav_.route() || !nav_.route()->hdr.count) { setMode(BoatMode::Parked, "no route"); return; }
    if (runBacktrack(hdg, spd)) return;  // back to the sector the way we came
    if (loiterUntil_ && int32_t(now - loiterUntil_) < 0) { *spd = 0; return; }
    loiterUntil_ = 0;
    Guidance g = nav_.follow(now);
    if (g.arrived) {
        const Waypoint& w = nav_.route()->wp[nav_.index()];
        if (pendingRoute_) { activatePending(); return; }
        if (w.flags & WP_SENSE) { startVerify(now, BoatMode::Patrol); nav_.advance(); return; }
        if (w.loiter_s) loiterUntil_ = now + w.loiter_s * 1000UL;
        nav_.advance();
        g = nav_.follow(now);
    }
    *hdg = g.headingDeg;
    *spd = g.hold ? 0 : g.speedMs;
}

bool Boat::runGoTo(Vec2 target, float speed, float radius, float* hdg, float* spd) {
    Guidance g = nav_.goTo(target, speed, radius);
    *hdg = g.headingDeg;
    *spd = g.hold ? 0 : g.speedMs;
    return g.arrived;
}

// ------------------------------------------------------------------ water-only transits
bool Boat::runVias(float* hdg, float* spd) {
    if (viaI_ >= viaN_) return false;
    if (runGoTo(via_[viaI_], cfg::CRUISE_SPEED_MS, 2.0f, hdg, spd)) viaI_++;
    return true;
}

bool Boat::runBacktrack(float* hdg, float* spd) {
    if (backI_ < 0) return false;
    if (backI_ >= viaN_) backI_ = int8_t(viaN_) - 1;
    if (backI_ < 0) { viaN_ = viaI_ = 0; return false; }
    if (runGoTo(via_[backI_], cfg::CRUISE_SPEED_MS, 2.0f, hdg, spd)) {
        backI_--;
        if (backI_ < 0) {
            viaN_ = viaI_ = 0;
            nav_.joinNearest(nav_.position());  // rejoin the route at the nearest leg, from water we know
        }
    }
    return true;
}

bool Boat::runReturn(int park, float* hdg, float* spd) {
    const Route& r = routes_[active_];
    Vec2 parkPos = nav_.waypointLocal(r.park[park]);
    if (runBacktrack(hdg, spd)) return false;
    if (!retPlanned_) {
        retPlanned_ = true;
        retWp_ = retGoal_ = -1;
        int n = r.hdr.count;
        if (n >= 2 && nav_.route() == &r) {
            float bd = 1e9f;
            for (int i = 0; i < n; i++) {
                float d = norm(nav_.waypointLocal(r.wp[i]) - parkPos);
                if (d < bd) { bd = d; retGoal_ = int16_t(i); }
            }
            int idx = nav_.index() % n;
            int prev = (idx + n - 1) % n;
            if (r.hdr.loop) {
                int fwd = (retGoal_ - idx + n) % n, bwd = (prev - retGoal_ + n) % n;
                if (fwd <= bwd) { retWp_ = int16_t(idx); retStep_ = 1; }
                else { retWp_ = int16_t(prev); retStep_ = -1; }
            } else if (retGoal_ >= idx) { retWp_ = int16_t(idx); retStep_ = 1; }
            else { retWp_ = int16_t(idx > 0 ? idx - 1 : 0); retStep_ = -1; }
        }
    }
    if (retWp_ >= 0) {
        // Route points are only guides home: a wide arrival radius keeps a limping
        // boat (one thruster, FW-14) from circling them.
        if (runGoTo(nav_.waypointLocal(r.wp[retWp_]), cfg::CRUISE_SPEED_MS, 5.0f, hdg, spd)) {
            if (retWp_ == retGoal_) retWp_ = -1;
            else retWp_ = int16_t((retWp_ + retStep_ + r.hdr.count) % r.hdr.count);
        }
        return false;
    }
    return runGoTo(parkPos, cfg::CRUISE_SPEED_MS, 2.0f, hdg, spd);
}

// ------------------------------------------------------------------ verify
void Boat::startVerify(uint32_t now, BoatMode resumeTo) {
    resumeMode_ = resumeTo;
    verPh_ = VerPh::Hold;
    verStart_ = now;
    verCentre_ = nav_.position();
    verLeg_ = 0;
    verHits_ = 0;
    verBest_ = OilStatus::Clean;
    verBraked_ = false;
    for (float& e : verEdge_) e = 0;
    setMode(BoatMode::Verify, "hold and verify");
}

void Boat::runVerify(uint32_t now, float* hdg, float* spd) {
    *spd = 0;
    switch (verPh_) {
        case VerPh::Hold: {
            // Hold 30 to 60 s. Readings are fed in slowStep. End early at 30 s
            // if nothing was seen (false trigger).
            uint32_t t = now - verStart_;
            if ((t >= cfg::VERIFY_HOLD_MIN_MS && verHits_ == 0) || t >= cfg::VERIFY_HOLD_MAX_MS ||
                (t >= cfg::VERIFY_HOLD_MIN_MS && verBest_ == OilStatus::High)) {
                if (verHits_ == 0) { verPh_ = VerPh::Done; break; }
                verPh_ = VerPh::LegOut;
                verLeg_ = 0;
                verStart_ = now;
                return;
            }
            // Hold station over the detection point against wind and current.
            if (verBraked_ && !goToVerify_ && norm(nav_.position() - verCentre_) > 0.5f)
                runGoTo(verCentre_, cfg::SLOW_SPEED_MS, 0.3f, hdg, spd);
            return;
        }
        case VerPh::LegOut: {
            // Map the slick edge: four 5 m legs N/E/S/W at 0.15 m/s; the edge
            // is the first clean reading on each leg.
            Vec2 end = verCentre_ + fromBearing(verLeg_ * 90.0f, 5.0f);
            float d = norm(nav_.position() - verCentre_);
            bool clean = lastReading_.valid && now - lastReading_.ms < 1500 && lastReading_.cls == OilStatus::Clean;
            if ((clean && d > 0.3f) || runGoTo(end, cfg::SLOW_SPEED_MS, 0.5f, hdg, spd) || now - verStart_ > 60000) {
                verEdge_[verLeg_] = fminf(d, 5.0f);
                verPh_ = VerPh::LegBack;
                verStart_ = now;
                *spd = 0;
                return;
            }
            runGoTo(end, cfg::SLOW_SPEED_MS, 0.5f, hdg, spd);
            return;
        }
        case VerPh::LegBack:
            if (runGoTo(verCentre_, cfg::SLOW_SPEED_MS, 0.6f, hdg, spd) || now - verStart_ > 60000) {
                verStart_ = now;
                if (++verLeg_ >= 4) verPh_ = VerPh::Done;
                else verPh_ = VerPh::LegOut;
                *spd = 0;
            }
            return;
        case VerPh::Done: {
            if (verHits_ && !goToVerify_) {
                float r = (verEdge_[0] + verEdge_[1] + verEdge_[2] + verEdge_[3]) / 4;
                drift_.add(verCentre_, now);
                OilReading rep = lastReading_;
                raiseAlert(rep, verBest_ == OilStatus::Clean ? OilStatus::Suspected : verBest_,
                           verBest_ == OilStatus::High ? 90 : 60);
                (void)r;
            }
            if (goToVerify_) {
                // Answer the control centre's mesh confirmation request (FW-23).
                MsgConfirm c{};
                c.orig_node = confirmNode_;
                c.orig_alert = confirmAlert_;
                c.status = uint8_t(verHits_ ? (verBest_ == OilStatus::Clean ? OilStatus::Suspected : verBest_)
                                            : OilStatus::Clean);
                fillPos(&c.lat_e7, &c.lon_e7);
                mesh_.send(cfg::GATEWAY_ADDR, MsgType::Confirm, &c, sizeof c, Mesh::PRIO_ALERT);
                goToVerify_ = false;
                backI_ = int8_t(viaN_) - 1;  // retrace the via points to get home over water
            }
            setMode(resumeMode_, verHits_ ? "verify done, slick mapped" : "verify done, nothing seen");
            return;
        }
    }
}

void Boat::raiseAlert(const OilReading& r, OilStatus st, uint8_t conf) {
    MsgAlert a{};
    a.utc = utcNow();
    fillPos(&a.lat_e7, &a.lon_e7);
    a.hdop_d10 = uint8_t(clampf(nav_.hdop() * 10, 0, 255));
    a.blue_445 = uint16_t(clampf(r.blue445, 0, 65535));
    a.red_680 = uint16_t(clampf(r.red, 0, 65535));
    a.ratio_e3 = uint16_t(clampf(r.ratio * 1000, 0, 65535));
    a.status = uint8_t(st);
    a.confidence_pct = conf;
    float D = pings_.state().waterDepthM;
    a.depth_cm = D > 0 ? uint8_t(clampf(D * 100, 0, 254)) : 255;
    a.battery_pct = uint8_t(energy_.soc() * 100);
    float dir, sp;
    if (drift_.estimate(&dir, &sp)) {  // FW-24
        a.drift_dir_deg = uint16_t(dir);
        a.drift_cms = uint8_t(clampf(sp * 100, 0, 255));
    } else {
        a.drift_dir_deg = 0xFFFF;
    }
    if (mode_ == BoatMode::Verify && verPh_ == VerPh::Done)
        a.edge_radius_m = uint8_t((verEdge_[0] + verEdge_[1] + verEdge_[2] + verEdge_[3]) / 4 + 0.5f);
    a.detections = drift_.count();
    a.tide_phase = tide_.phase(a.utc);
    lastAlertId_ = alerts_.add(a, b_->millis());
    b_->log("[%lu] ALERT #%u %s conf %u%% at (%.1f, %.1f)", (unsigned long)b_->millis(), lastAlertId_,
            st == OilStatus::High ? "HIGH CONFIDENCE" : st == OilStatus::Suspected ? "OIL SUSPECTED" : "ALGAE_BLOOM",
            conf, nav_.position().x, nav_.position().y);
}

// =================================================================== slow (1 Hz)
void Boat::slowStep(uint32_t now) {
    energy_.tick(now, utcNow());
    bay_.update(b_->bay(), b_->leakDetected(), now);

    // ---- oil readings
    OilReading r;
    if (oil_.take(&r)) {
        lastReading_ = r;
        OilAlertLogic::Decision d = oilLogic_.feed(r, nav_.position(), now);
        if (mode_ == BoatMode::Verify && verPh_ == VerPh::Hold) {
            if (r.cls == OilStatus::Suspected) verHits_++;
            if (d.status == OilStatus::High) verBest_ = OilStatus::High;
            else if (r.cls == OilStatus::Suspected && verBest_ == OilStatus::Clean) verBest_ = OilStatus::Suspected;
        }
        // While confirming a neighbour's alert the answer goes back as a
        // Confirm message, not as a second alert for the same slick.
        bool confirming = goToVerify_ && (mode_ == BoatMode::GoTo || mode_ == BoatMode::Verify);
        if (d.raise && !confirming) {
            raiseAlert(r, d.status, d.confidence);
            // FW-23 alert first, then hold and verify.
            if (d.status != OilStatus::AlgaeBloom && (mode_ == BoatMode::Patrol || mode_ == BoatMode::Parked))
                startVerify(now, mode_);
            if (d.status == OilStatus::Suspected || d.status == OilStatus::High) drift_.add(nav_.position(), now);
        }
    }

    // ---- flooding SOS x3, 10 s apart (FW-25)
    if (mode_ == BoatMode::LeakSos && sosSent_ < cfg::SOS_REPEATS && now - lastSosMs_ >= 10000) {
        MsgSos s{};
        s.utc = utcNow();
        fillPos(&s.lat_e7, &s.lon_e7);
        s.reason = bay_.leak() ? 1 : 2;
        s.repeat = ++sosSent_;
        mesh_.send(cfg::BROADCAST_ADDR, MsgType::Sos, &s, sizeof s, Mesh::PRIO_SOS);
        lastSosMs_ = now;
    }

    // ---- faults word
    const SonarState& s = pings_.state();
    uint16_t f = faults_ & (F_STUCK | F_LEAK);
    if (nav_.gnssPoor()) f |= F_GNSS_POOR;
    if (nav_.gnssLost()) f |= F_GNSS_LOST;
    if (!s.flsValid) f |= F_FLS_INVALID;
    if (!s.depthValid) f |= F_DEPTH_INVALID;
    if (!s.ultraValid) f |= F_ULTRA_INVALID;
    if (prop_.sideDisabled(Side::Port)) f |= F_CLOG_PORT;
    if (prop_.sideDisabled(Side::Stbd)) f |= F_CLOG_STBD;
    if (prop_.hot()) f |= F_ESC_HOT;
    if (bay_.leak()) f |= F_LEAK;
    if (bay_.ventBlocked()) f |= F_VENT_BLOCKED;
    if (bay_.desiccantService()) f |= F_DESICCANT;
    if (oil_.windowDirty()) f |= F_WINDOW_DIRTY;
    if (energy_.mode() != PowerMode::Full) f |= F_LOW_BATTERY;
    if (energy_.chargeTempFault()) f |= F_CHARGE_TEMP;
    uint32_t heard = mesh_.lastGatewayHeardMs();
    uint32_t sinceGw = now - (heard ? heard : 0);
    if (sinceGw > cfg::GATEWAY_LOST_MS) f |= F_GATEWAY_LOST;
    // One-shot events for service flags (FW-26, FW-27, FW-3) and overheat.
    uint16_t rising = f & ~faults_;
    if (rising & F_VENT_BLOCKED) sendEvent(EventCode::ServiceVent);
    if (rising & F_DESICCANT) sendEvent(EventCode::ServiceDesiccant);
    if (rising & F_WINDOW_DIRTY) sendEvent(EventCode::WindowDirty);
    if (rising & F_ESC_HOT) sendEvent(EventCode::Overheat);
    if (rising & F_GNSS_LOST) sendEvent(EventCode::GnssLost);
    if (rising & F_LOW_BATTERY) sendEvent(EventCode::LowBattery, uint16_t(energy_.soc() * 100));
    faults_ = f;

    // ---- clog events (FW-14)
    Side sd;
    if (prop_.takePurgeEvent(&sd)) sendEvent(EventCode::ClogPurge, uint16_t(sd));
    if (prop_.takeClogFailEvent(&sd)) {
        sendEvent(EventCode::ClogFailed, uint16_t(sd));
        if (mode_ == BoatMode::Patrol) setMode(BoatMode::Returning, "thruster clogged, limping home");
        else limpHomePending_ = true;  // e.g. mid hazard stop: go home once back on patrol
    }
    if (limpHomePending_ && (mode_ == BoatMode::Patrol || mode_ == BoatMode::GoTo)) {
        limpHomePending_ = false;
        setMode(BoatMode::Returning, "thruster clogged, limping home");
    }

    // ---- stuck detection while under way (GNSS + IMU)
    bool underway = mode_ == BoatMode::Patrol || mode_ == BoatMode::Returning || mode_ == BoatMode::GoTo;
    if (underway && prop_.totalW() > 0.5f && !loiterUntil_) {
        if (!progressMs_) { progressMs_ = now; progressRef_ = nav_.position(); }
        if (norm(nav_.position() - progressRef_) > cfg::STUCK_MIN_PROGRESS_M) {
            progressMs_ = now; progressRef_ = nav_.position();
        } else if (now - progressMs_ > cfg::STUCK_DETECT_MS && nav_.positionValid() && !nav_.gnssLost()) {
            avoidResume_ = mode_;
            setMode(BoatMode::Stuck, "no progress for 20 s");
            stuckTries_ = 0;
            stuckPhaseStart_ = now;
            progressMs_ = 0;
        }
    } else progressMs_ = 0;

    // ---- patrol scheduling (mission profile, FW-18, FW-19, FW-13)
    uint32_t utc = utcNow();
    bool tideOk = !tide_.known(utc) || tide_.patrolWindow(utc);
    bool energyOk = energy_.mode() == PowerMode::Full && energy_.patrolMinutesLeft() > 1 && energy_.propulsionAllowed();
    bool windOk = windMs_ <= cfg::WIND_PARK_MS;
    if (windMs_ < cfg::WIND_PARK_MS - 1) { if (!windCalmSince_) windCalmSince_ = now; } else windCalmSince_ = 0;
    bool windSettled = windCalmSince_ && now - windCalmSince_ > 30UL * 60 * 1000;
    if (windParked_ && windSettled) windParked_ = false;
    // A boat limping on one thruster stays parked until serviced or the
    // control centre clears the fault.
    bool haveRoute = routes_[active_].valid() && !prop_.limping();
    if (mode_ == BoatMode::Patrol) {
        energy_.consumePatrol(1.0f / 60);
        if (!energyOk || (!tideOk && !forcePatrol_) || !windOk) {
            forcePatrol_ = false;
            if (!windOk) windParked_ = true;
            setMode(BoatMode::Returning, !windOk ? "wind > 6 m/s (FW-13)" : !energyOk ? "energy budget" : "tide window closed");
        }
    } else if (mode_ == BoatMode::Parked && !held_ && haveRoute && energyOk &&
               (tideOk || forcePatrol_) && windOk && !windParked_) {
        if (!nav_.route()) nav_.setRoute(&routes_[active_]);
        nav_.joinNearest(nav_.position());
        setMode(BoatMode::Patrol, forcePatrol_ ? "control centre" : "patrol window open");
    } else if (energy_.mode() != PowerMode::Full &&
               (mode_ == BoatMode::Patrol || mode_ == BoatMode::GoTo) && energy_.propulsionAllowed()) {
        setMode(BoatMode::Returning, "low battery");
    }

    // ---- gateway lost for 6 h -> rendezvous
    if (sinceGw > cfg::GATEWAY_RENDEZVOUS_MS && (mode_ == BoatMode::Patrol || mode_ == BoatMode::Parked) &&
        energy_.propulsionAllowed() && routes_[active_].hdr.park_count)
        setMode(BoatMode::Rendezvous, "gateway silent 6 h");
    if (mode_ == BoatMode::Hold && !held_ && sinceGw < cfg::GATEWAY_LOST_MS) setMode(BoatMode::Parked, "gateway back");

    // ---- alerts (FW-22) and heartbeat
    MsgAlert a;
    if (alerts_.due(now, &a)) mesh_.send(cfg::GATEWAY_ADDR, MsgType::Alert, &a, sizeof a, Mesh::PRIO_ALERT);
    uint32_t hb = mode_ == BoatMode::LowPower ? 3 * cfg::HEARTBEAT_MS : cfg::HEARTBEAT_MS;
    if (now - lastStatus_ >= hb) { lastStatus_ = now; sendStatus(); }
}

// =================================================================== comms
void Boat::sendStatus() {
    MsgStatus s{};
    s.utc = utcNow();
    fillPos(&s.lat_e7, &s.lon_e7);
    s.heading_d10 = uint16_t(headingEst_.heading() * 10);
    s.speed_cms = uint8_t(clampf(fabsf(speedModel_.speed()) * 100, 0, 255));
    s.mode = uint8_t(mode_);
    s.faults = faults_;
    s.soc_pct = uint8_t(energy_.soc() * 100);
    float D = pings_.state().waterDepthM;
    s.depth_cm = D > 0 ? uint8_t(clampf(D * 100, 0, 254)) : 255;
    s.route_version = routes_[active_].hdr.version;
    s.wp_index = nav_.index();
    s.pending_alerts = alerts_.pending();
    s.bay_rh_pct = uint8_t(b_->bay().humidity_pct);
    s.hdop_d10 = uint8_t(clampf(nav_.hdop() * 10, 0, 255));
    s.patrol_min_left = uint8_t(clampf(energy_.patrolMinutesLeft(), 0, 255));
    mesh_.send(cfg::GATEWAY_ADDR, MsgType::Status, &s, sizeof s);
}

void Boat::sendEvent(EventCode c, uint16_t detail) {
    MsgEvent e{};
    e.utc = utcNow();
    fillPos(&e.lat_e7, &e.lon_e7);
    e.code = uint8_t(c);
    e.detail = detail;
    mesh_.send(cfg::GATEWAY_ADDR, MsgType::Event, &e, sizeof e);
    b_->log("[%lu] event %u (%u)", (unsigned long)b_->millis(), unsigned(c), detail);
}

void Boat::onFrame(const Frame& f, int16_t) {
    switch (f.type) {
        case MsgType::AlertAck:
            if (f.len >= sizeof(MsgAlertAck)) {
                MsgAlertAck a; memcpy(&a, f.payload, sizeof a);
                if (alerts_.ack(a.alert_id)) b_->log("[%lu] alert #%u acknowledged", (unsigned long)b_->millis(), a.alert_id);
            }
            break;
        case MsgType::RouteBegin:
            if (f.len >= sizeof(MsgRouteBegin)) { MsgRouteBegin m; memcpy(&m, f.payload, sizeof m); handleRouteBegin(m); }
            break;
        case MsgType::RouteChunk:
            handleRouteChunk(f.payload, f.len);
            break;
        case MsgType::RouteCommit:
            if (f.len >= sizeof(MsgRouteCommit)) { MsgRouteCommit m; memcpy(&m, f.payload, sizeof m); handleRouteCommit(m); }
            break;
        case MsgType::Command:
            if (f.len >= sizeof(MsgCommand)) { MsgCommand c; memcpy(&c, f.payload, sizeof c); handleCommand(c); }
            break;
        case MsgType::Tide:
            if (f.len >= 1) { MsgTide t{}; memcpy(&t, f.payload, f.len < sizeof t ? f.len : sizeof t); tide_.set(t); }
            break;
        case MsgType::Weather:
            if (f.len >= sizeof(MsgWeather)) {
                MsgWeather w; memcpy(&w, f.payload, sizeof w);
                windMs_ = w.wind_dms / 10.0f;
                windFromDeg_ = w.wind_from_deg;
            }
            break;
        case MsgType::Confirm:
            if (f.len >= sizeof(MsgConfirm)) {
                MsgConfirm c; memcpy(&c, f.payload, sizeof c);
                if (c.orig_node == b_->nodeId()) alerts_.addConfirmation(c.orig_alert, OilStatus(c.status));
            }
            break;
        default:
            break;
    }
}

void Boat::handleCommand(const MsgCommand& c) {
    bool ok = true;
    switch (Cmd(c.cmd)) {
        case Cmd::Hold:
            held_ = true;
            if (mode_ != BoatMode::LeakSos && mode_ != BoatMode::Capsized) setMode(BoatMode::Hold, "control centre");
            break;
        case Cmd::Resume:
            held_ = false;
            if (mode_ == BoatMode::Hold || mode_ == BoatMode::Stuck) setMode(BoatMode::Parked, "control centre resume");
            break;
        case Cmd::ReturnToPark:
            ok = energy_.propulsionAllowed() && routes_[active_].hdr.park_count;
            if (ok) setMode(BoatMode::Returning, "control centre");
            break;
        case Cmd::GoToVerify:
            ok = energy_.propulsionAllowed() && frame_.hasOrigin();
            if (ok) {
                goToTarget_ = frame_.toLocal(fromE7(c.lat_e7), fromE7(c.lon_e7));
                goToVerify_ = true;
                confirmNode_ = uint16_t(c.param >> 0);  // param = node that raised the alert
                confirmAlert_ = c.cmd_id;               // cmd_id carries its alert id
                setMode(BoatMode::GoTo, "confirm neighbour's alert");
            }
            break;
        case Cmd::PatrolNow:
            ok = energy_.propulsionAllowed();
            if (ok) { forcePatrol_ = true; held_ = false; if (mode_ == BoatMode::Hold) setMode(BoatMode::Parked, "patrol now"); }
            break;
        case Cmd::RequestStatus:
            sendStatus();
            break;
        case Cmd::ClearFaults:
            prop_.clearFaults();
            faults_ &= ~F_STUCK;
            avoidRepeats_ = stuckTries_ = 0;
            if (mode_ == BoatMode::Stuck) setMode(BoatMode::Parked, "faults cleared");
            break;
        case Cmd::PurgeThrusters:
            prop_.clearFaults();
            break;
        case Cmd::SetPatrolBudget:
            energy_.setOverride(c.param);
            break;
        case Cmd::Via: {
            uint8_t i = uint8_t(c.param & 0xFF);
            if (i == 0) { viaN_ = viaI_ = 0; backI_ = -1; }
            ok = frame_.hasOrigin() && i == viaN_ && viaN_ < MAX_VIA;
            if (ok) { via_[viaN_++] = frame_.toLocal(fromE7(c.lat_e7), fromE7(c.lon_e7)); viaI_ = 0; }
            break;
        }
        default:
            ok = false;
    }
    MsgCommandAck a{c.cmd_id, uint8_t(ok)};
    mesh_.send(cfg::GATEWAY_ADDR, MsgType::CommandAck, &a, sizeof a);
}

void Boat::handleRouteBegin(const MsgRouteBegin& m) {
    if (m.hdr.version == routes_[active_].hdr.version && routes_[active_].valid()) {
        sendRouteStatus(2);  // already running this version
        return;
    }
    if (pendingRoute_ && m.hdr.version == routes_[active_ ^ 1].hdr.version) {
        sendRouteStatus(1);  // already stored, waiting for the next waypoint
        return;
    }
    bool ok = rx_.begin(m.hdr);
    b_->log("[%lu] route v%u upload started (%u wp)%s", (unsigned long)b_->millis(), m.hdr.version, m.hdr.count,
            ok ? "" : " REFUSED");
    if (!ok) sendRouteStatus(3);
}

void Boat::handleRouteChunk(const uint8_t* p, uint8_t len) {
    if (len < sizeof(MsgRouteChunkHdr)) return;
    MsgRouteChunkHdr h;
    memcpy(&h, p, sizeof h);
    if (h.n > cfg::WAYPOINTS_PER_CHUNK && !h.park) return;
    if (sizeof h + h.n * sizeof(Waypoint) > len) return;
    Waypoint w[cfg::MAX_PARK_POINTS > cfg::WAYPOINTS_PER_CHUNK ? cfg::MAX_PARK_POINTS : cfg::WAYPOINTS_PER_CHUNK];
    if (h.n > sizeof w / sizeof w[0]) return;
    memcpy(w, p + sizeof h, h.n * sizeof(Waypoint));
    rx_.chunk(h.version, h.first, w, h.n, h.park != 0);
}

void Boat::sendRouteStatus(uint8_t state) {
    MsgRouteStatus s{};
    s.version = state == 2 ? routes_[active_].hdr.version
              : state == 1 && pendingRoute_ ? routes_[active_ ^ 1].hdr.version : rx_.version();
    s.state = state;
    s.missing = rx_.active() ? rx_.missingMask() : 0;
    mesh_.send(cfg::GATEWAY_ADDR, MsgType::RouteStatus, &s, sizeof s);
}

void Boat::handleRouteCommit(const MsgRouteCommit& m) {
    if (m.version == routes_[active_].hdr.version && routes_[active_].valid()) { sendRouteStatus(2); return; }
    if (pendingRoute_ && m.version == routes_[active_ ^ 1].hdr.version) { sendRouteStatus(1); return; }
    if (!rx_.active() || rx_.version() != m.version) { sendRouteStatus(3); return; }
    if (!rx_.complete()) { sendRouteStatus(0); return; }  // gateway resends the missing chunks
    uint8_t slot = active_ ^ 1;
    if (!rx_.commit(&routes_[slot])) { b_->log("route v%u CRC mismatch", m.version); sendRouteStatus(3); return; }
    saveRoute(slot);
    pendingRoute_ = true;
    b_->log("[%lu] route v%u stored, %s", (unsigned long)b_->millis(), m.version,
            m.activate_now ? "activating now" : "activating at next waypoint");
    // Not on a route right now, or asked to switch at once: switch immediately.
    if (m.activate_now || mode_ != BoatMode::Patrol) activatePending();
    else sendRouteStatus(1);
}

void Boat::activatePending() {
    if (!pendingRoute_) return;
    pendingRoute_ = false;
    active_ ^= 1;
    b_->storeSave("route_sel", &active_, 1);
    const Route& r = routes_[active_];
    if (!frame_.hasOrigin()) frame_.setOrigin(fromE7(r.wp[0].lat_e7), fromE7(r.wp[0].lon_e7));
    nav_.setRoute(&routes_[active_]);
    nav_.joinNearest(nav_.position());
    sendRouteStatus(2);
    sendEvent(EventCode::RouteActivated, r.hdr.version);
}

}  // namespace ms60
