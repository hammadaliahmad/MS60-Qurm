#include "sensing.h"

#include <stdlib.h>
#include <string.h>

namespace ms60 {

// ------------------------------------------------------------------ echoes
uint8_t detectEchoes(const uint16_t* env, size_t n, float sampleHz, float c, float blindM, float maxM,
                     uint16_t noiseFloor, Echo* out, uint8_t maxOut) {
    // Threshold crossing with hysteresis; one echo per excursion, reported at
    // its rising edge (the leading edge is the nearest surface of a target).
    uint16_t on = uint16_t(noiseFloor * 2), off = uint16_t(noiseFloor + noiseFloor / 2);
    uint8_t k = 0;
    bool inEcho = false;
    float peak = 0;
    for (size_t i = 0; i < n && k < maxOut; i++) {
        float r = (i / sampleHz) * c * 0.5f;
        if (r < blindM) continue;
        if (r > maxM) break;
        if (!inEcho && env[i] >= on) {
            inEcho = true;
            out[k].range_m = r;
            peak = env[i];
        } else if (inEcho) {
            if (env[i] > peak) peak = env[i];
            if (env[i] < off) {
                out[k++].strength = peak / float(noiseFloor ? noiseFloor : 1);
                inEcho = false;
            }
        }
    }
    if (inEcho && k < maxOut) out[k++].strength = peak / float(noiseFloor ? noiseFloor : 1);
    return k;
}

// ------------------------------------------------------------------ FLS geometry
FlsGate flsGate(float D, float pitchDeg) {
    const float h = cfg::FLS_DEPTH_BELOW_WL_M;
    float lowerDown = cfg::FLS_TILT_DEG + cfg::FLS_BEAM_V_DEG / 2 - pitchDeg;  // bow up = less down
    float upperUp = -(cfg::FLS_TILT_DEG - cfg::FLS_BEAM_V_DEG / 2) + pitchDeg;
    FlsGate g;
    g.bedRangeM = (lowerDown > 0.5f && D > h) ? (D - h) / sinf(deg2rad(lowerDown)) : 99.0f;
    g.surfRangeM = (upperUp > 0.1f) ? h / sinf(deg2rad(upperUp)) : 99.0f;
    float m = g.bedRangeM < g.surfRangeM ? g.bedRangeM : g.surfRangeM;
    g.usableM = clampf(0.85f * m, 0, cfg::FLS_MAX_RANGE_M);
    return g;
}

float depthSpeedCap(float D) {
    if (D < 0) return cfg::SLOW_SPEED_MS;  // unknown: creep
    if (D < cfg::STOP_DEPTH_M) return -1.0f;
    if (D < cfg::SHALLOW_DEPTH_M) return cfg::SHALLOW_SPEED_MS;
    return cfg::CRUISE_SPEED_MS;
}

// ------------------------------------------------------------------ grid
void ObstacleGrid::reset(Vec2 c) {
    memset(stamp_, 0, sizeof stamp_);
    centre_ = c;
}

bool ObstacleGrid::cell(Vec2 p, int* ix, int* iy) const {
    const float half = cfg::GRID_CELLS * cfg::GRID_CELL_M * 0.5f;
    int x = int(floorf((p.x - centre_.x + half) / cfg::GRID_CELL_M));
    int y = int(floorf((p.y - centre_.y + half) / cfg::GRID_CELL_M));
    if (x < 0 || y < 0 || x >= cfg::GRID_CELLS || y >= cfg::GRID_CELLS) return false;
    *ix = x; *iy = y;
    return true;
}

void ObstacleGrid::recentre(Vec2 boat) {
    int dx = int(roundf((boat.x - centre_.x) / cfg::GRID_CELL_M));
    int dy = int(roundf((boat.y - centre_.y) / cfg::GRID_CELL_M));
    if (abs(dx) < 20 && abs(dy) < 20) return;  // 2 m
    static uint16_t tmp[cfg::GRID_CELLS][cfg::GRID_CELLS];
    memset(tmp, 0, sizeof tmp);
    for (int x = 0; x < cfg::GRID_CELLS; x++)
        for (int y = 0; y < cfg::GRID_CELLS; y++) {
            int sx = x + dx, sy = y + dy;
            if (sx >= 0 && sy >= 0 && sx < cfg::GRID_CELLS && sy < cfg::GRID_CELLS) tmp[x][y] = stamp_[sx][sy];
        }
    memcpy(stamp_, tmp, sizeof tmp);
    centre_.x += dx * cfg::GRID_CELL_M;
    centre_.y += dy * cfg::GRID_CELL_M;
}

static inline uint16_t secStamp(uint32_t now) { return uint16_t((now / 1000) % 65535) + 1; }

void ObstacleGrid::mark(Vec2 p, uint32_t now) {
    int x, y;
    if (cell(p, &x, &y)) stamp_[x][y] = secStamp(now);
}

float ObstacleGrid::corridor(Vec2 p, float brg, float len, float halfW, uint32_t now) const {
    Vec2 fwd = fromBearing(brg, 1), right = fromBearing(brg + 90, 1);
    uint16_t cur = secStamp(now);
    float worst = 0;
    const float step = cfg::GRID_CELL_M * 0.5f;
    for (float a = 0; a <= len; a += step)
        for (float s = -halfW; s <= halfW; s += step) {
            int x, y;
            if (!cell(p + fwd * a + right * s, &x, &y) || !stamp_[x][y]) continue;
            uint16_t age = uint16_t((cur + 65535 - stamp_[x][y]) % 65535);
            float conf = 1.0f - age / (cfg::GRID_FADE_MS / 1000.0f);
            if (conf > worst) worst = conf;
        }
    return worst;
}

bool ObstacleGrid::bestHeading(Vec2 p, float want, float len, float halfW, uint32_t now, float* out) const {
    for (int d = 0; d <= 120; d += 15) {  // 15 deg steps clear the 10.75 deg sonar half-beam
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            if (d == 0 && sgn > 0) continue;
            float h = wrap360(want + sgn * d);
            if (corridor(p, h, len, halfW, now) < 0.2f) { *out = h; return true; }
        }
    }
    return false;
}

int ObstacleGrid::occupied(uint32_t now) const {
    int n = 0;
    uint16_t cur = secStamp(now);
    for (auto& row : stamp_)
        for (uint16_t s : row)
            if (s && uint32_t((cur + 65535 - s) % 65535) < cfg::GRID_FADE_MS / 1000) n++;
    return n;
}

// ------------------------------------------------------------------ ultrasonics
float ultraMountBearing(uint8_t i) {
    static const float b[NUM_ULTRASONICS] = {0, 45, 90, 180, -90, -45};
    return b[i];
}
static float ultraMountX(uint8_t i) {  // metres forward of the CG (X 260.6)
    static const float x[NUM_ULTRASONICS] = {0.32f, 0.26f, 0.04f, -0.24f, 0.04f, 0.26f};
    return x[i];
}

// ------------------------------------------------------------------ scheduler
void PingScheduler::begin(Board* b) {
    b_ = b;
    for (int i = 0; i < NUM_ULTRASONICS; i++) { s_.ultraM[i] = -1; s_.ultraMs[i] = 0; s_.ultraTimeouts[i] = 0; }
}

void PingScheduler::startNext(uint32_t now, int dir) {
    // Travel direction first (FW-9): the forward sonar runs at 15 Hz while
    // moving ahead; the depth sonar every 200 ms; ultrasonics fill the gaps,
    // ordered so the probes facing the direction of travel come first.
    bool flsDue = dir >= 0 && now - s_.lastFlsMs >= cfg::FLS_PERIOD_MS;
    bool depthDue = now - s_.lastDepthMs >= 200;
    if (flsDue && b_->startSonar(SonarId::Forward)) {
        active_ = Active::Fls; startedMs_ = now; s_.lastFlsMs = now; return;
    }
    if (depthDue && b_->startSonar(SonarId::Depth)) {
        active_ = Active::Depth; startedMs_ = now; s_.lastDepthMs = now; return;
    }
    static const uint8_t fwdOrder[] = {0, 5, 1, 4, 2, 3};
    static const uint8_t revOrder[] = {3, 4, 2, 0, 5, 1};
    const uint8_t* order = dir < 0 ? revOrder : fwdOrder;
    uint8_t i = order[ultraCursor_ % NUM_ULTRASONICS];
    ultraCursor_++;
    if (b_->startUltrasonic(i)) { active_ = Active::Ultra; activeIdx_ = i; startedMs_ = now; }
}

void PingScheduler::finishFls(const PingResult& r, float pitch, float pitchNow, Vec2 pos, float hdg, ObstacleGrid* g, uint32_t now) {
    if (r.timed_out) {
        if (++s_.flsTimeouts >= 5) s_.flsValid = false;
        return;
    }
    s_.flsTimeouts = 0;
    s_.flsValid = true;
    // Mask the bed and surface returns using the depth sonar (FW-6).
    float D = s_.waterDepthM > 0 ? s_.waterDepthM : 0.30f;
    FlsGate gate = flsGate(D, pitch);
    // The surface and bed returns follow the instantaneous pitch, not the
    // trim: limit the usable range to where they could be with the current
    // pitch (0.5 deg margin for IMU lag), so a wave lifting the bow does not
    // turn the surface return into a hazard, nor a wave dipping it the bed.
    FlsGate surfNow = flsGate(D, fmaxf(pitch, pitchNow) + 0.5f);
    FlsGate bedNow = flsGate(D, fminf(pitch, pitchNow) - 0.5f);
    float bedM = fminf(gate.bedRangeM, bedNow.bedRangeM);
    float usable = fminf(gate.usableM, 0.85f * fminf(surfNow.surfRangeM, bedNow.bedRangeM));
    float nearest = -1;
    for (uint8_t k = 0; k < r.n; k++) {
        float rr = r.echoes[k].range_m;
        if (rr < cfg::FLS_MIN_RANGE_M) continue;
        // The surface return is smeared by waves and trim: mask a band round it.
        if (rr > 0.8f * gate.surfRangeM && rr < 1.3f * gate.surfRangeM) continue;
        // Beyond the usable gate the return is the bed or the surface.
        if (rr >= usable || rr >= bedM - cfg::BED_MASK_MARGIN_M) break;
        nearest = rr;
        break;
    }
    s_.nearestEchoM = nearest;
    // Until the first depth ping the gate above uses a guessed 0.30 m, and in
    // shallower water the bed return would pass as an obstacle: do not count
    // hits (or mark the grid) before the depth is known.
    if (!s_.depthSeen) { s_.hazardHits = 0; s_.lastHitRangeM = -1; return; }
    if (nearest > 0) {
        if (g) g->mark(pos + fromBearing(hdg, nearest + 0.30f), now);  // sonar is 0.30 m ahead of CG
        // Two confirming pings at a consistent range = hazard.
        if (s_.lastHitRangeM > 0 && fabsf(nearest - s_.lastHitRangeM) < 0.25f) {
            if (++s_.hazardHits >= cfg::FLS_CONFIRM_PINGS) s_.hazardRangeM = nearest;
        } else {
            s_.hazardHits = 1;
        }
        s_.lastHitRangeM = nearest;
    } else {
        s_.hazardHits = 0;
        s_.lastHitRangeM = -1;
        s_.hazardRangeM = -1;  // echo gone: do not keep a stale hazard latched
    }
}

void PingScheduler::finishDepth(const PingResult& r) {
    if (r.timed_out) {
        if (++s_.depthTimeouts >= 5) s_.depthValid = false;
        return;
    }
    s_.depthTimeouts = 0;
    s_.depthValid = true;
    s_.depthSeen = true;
    if (r.n == 0) {  // FW-7: no echo is unsafe
        s_.depthNoEcho = true;
        s_.waterDepthM = -1;
        return;
    }
    s_.depthNoEcho = false;
    const float transducerDepth = (92.1f - 15.9f) / 1000.0f;
    s_.waterDepthM = transducerDepth + r.echoes[0].range_m * sinf(deg2rad(cfg::DEPTH_SONAR_TILT_DEG));
}

void PingScheduler::finishUltra(uint8_t i, const PingResult& r, Vec2 pos, float hdg, ObstacleGrid* g, uint32_t now) {
    if (r.timed_out) {
        if (s_.ultraTimeouts[i] < 255) s_.ultraTimeouts[i]++;
    } else {
        s_.ultraTimeouts[i] = 0;
        s_.ultraM[i] = r.n ? r.echoes[0].range_m : -1;
        s_.ultraMs[i] = now;
        if (r.n && g) {
            Vec2 mount = pos + fromBearing(hdg, ultraMountX(i));
            g->mark(mount + fromBearing(hdg + ultraMountBearing(i), r.echoes[0].range_m), now);
        }
    }
    int bad = 0;
    for (int k = 0; k < NUM_ULTRASONICS; k++) bad += s_.ultraTimeouts[k] >= 5;
    s_.ultraValid = bad < 3;
}

void PingScheduler::tick(uint32_t now, int dir, float pitch, float pitchNow, Vec2 pos, float hdg, ObstacleGrid* g) {
    if (active_ != Active::None) {
        PingResult r;
        switch (active_) {
            case Active::Fls:   r = b_->pollSonar(SonarId::Forward); break;
            case Active::Depth: r = b_->pollSonar(SonarId::Depth); break;
            case Active::Ultra: r = b_->pollUltrasonic(activeIdx_); break;
            default: break;
        }
        if (!r.done && now - startedMs_ >= cfg::PING_TIMEOUT_MS) { r.done = true; r.timed_out = true; }
        if (!r.done) return;
        switch (active_) {
            case Active::Fls:   finishFls(r, pitch, pitchNow, pos, hdg, g, now); break;
            case Active::Depth: finishDepth(r); break;
            case Active::Ultra: finishUltra(activeIdx_, r, pos, hdg, g, now); break;
            default: break;
        }
        active_ = Active::None;
    }
    startNext(now, dir);
}

float PingScheduler::ultraClearance(int dir, uint32_t now) const {
    float best = 99;
    for (uint8_t i = 0; i < NUM_ULTRASONICS; i++) {
        float b = ultraMountBearing(i);
        bool facing = dir >= 0 ? fabsf(b) <= 45 : fabsf(b) >= 90;
        if (!facing || s_.ultraM[i] < 0 || now - s_.ultraMs[i] > 1000) continue;
        if (s_.ultraM[i] < best) best = s_.ultraM[i];
    }
    return best;
}

}  // namespace ms60
