#include "sim_world.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "../src/core/config.h"
#include "../src/core/nav.h"
#include "../src/core/propulsion.h"
#include "../src/core/sensing.h"

namespace sim {

uint32_t g_ms = 0;
uint32_t g_utc0 = 0;
LocalFrame g_frame;
World g_world;
Medium g_medium;

float World::depthAt(Vec2 p) const {
    float d = baseDepth;
    for (auto& s : shallows) {
        // Mud bank: 8 cm plateau over the inner 40 %, sloping up to the creek bed.
        float k = norm(p - s.c) / s.r;
        if (k < 1) d = fminf(d, k < 0.4f ? 0.08f : 0.08f + (baseDepth - 0.08f) * (k - 0.4f) / 0.6f);
    }
    return d;
}

uint32_t loraAirtimeMs(size_t len) {
    const int SF = ms60::cfg::LORA_SF, CR = 1, DE = 0, IH = 0, CRC = 1;
    double tsym = double(1 << SF) / (ms60::cfg::LORA_BW_KHZ * 1000.0);
    double pre = (8 + 4.25) * tsym;
    double num = 8.0 * len - 4.0 * SF + 28 + 16 * CRC - 20 * IH;
    double n = 8 + fmax(ceil(num / (4.0 * (SF - 2 * DE))) * (CR + 4), 0);
    return uint32_t((pre + n * tsym) * 1000.0 + 0.5);
}

void Medium::transmit(RadioNode* from, const uint8_t* d, size_t n, uint32_t airtime) {
    frames++;
    air.push_back({from, std::vector<uint8_t>(d, d + n), g_ms + airtime});
}

void Medium::deliver() {
    while (!air.empty() && int32_t(g_ms - air.front().arriveMs) >= 0) {
        InFlight f = air.front();
        air.pop_front();
        Vec2 src = f.from->pos();
        for (RadioNode* n : nodes)
            if (n != f.from && norm(n->pos() - src) <= rangeM) n->inbox.push_back(f.data);
    }
}

// ---------------------------------------------------------------- physics
void SimBoat::step(float dt) {
    const float m = 7.5f, k = 3.125f, Iz = 0.10f, cYaw = 0.05f, arm = 0.044f;
    float tp = brakeP ? 0 : SpeedModel::thrustN(wPort);
    float ts = brakeS ? 0 : SpeedModel::thrustN(wStbd);
    bool inverted = fabsf(roll) > 120;
    if (inverted) tp = ts = 0;  // nozzles out of the water
    v += ((tp + ts) - k * v * fabsf(v)) / m * dt;
    if (brakeP || brakeS) v *= (1 - 2.0f * dt);
    float M = (tp - ts) * arm;  // port pushes harder -> bow to starboard (+)
    float rr = deg2rad(r);
    // Hull yaw damping grows with speed (keel bar and hull act as a fin).
    rr += (M - (cYaw * 3.0f + 1.0f * fabsf(v)) * rr) / Iz * dt;
    r = rad2deg(rr);
    hdg = wrap360(hdg + r * dt);
    Vec2 step = fromBearing(hdg, v * dt) + g_world.current * dt;
    p = p + step;
    distance += norm(step);
    // Collisions: bow (0.30 m ahead of CG) inside a root or branch.
    Vec2 bow = p + fromBearing(hdg, 0.30f);
    for (auto* list : {&g_world.roots, &g_world.branches})
        for (auto& c : *list)
            if (norm(bow - c.c) < c.r + 0.02f) {
                if (g_ms - lastCollisionMs > 3000) { collisions++; lastCollisionMs = g_ms; }
                v = fminf(v, 0);
            }
    // Forced capsize window, then passive self-righting (GZ > 0 from 5 to 175 deg).
    if (invertFrom && g_ms >= invertFrom && g_ms < invertTo) roll = 178;
    else if (fabsf(roll) > 1) roll *= (1 - 1.5f * dt);
    // Battery: 0.9 W electronics + thrusters, 154 Wh.
    soc -= (0.9f + fabsf(wPort) + fabsf(wStbd)) * dt / 3600.0f / 154.0f;
}

// ---------------------------------------------------------------- board
SimBoard::SimBoard(uint16_t id_, SimBoat* b) : id(id_), boat(b), rng_(0x1234567u * (id_ + 1)) {
    radio.pos = [this] { return boat->p; };
}

float SimBoard::noise(float sigma) {
    // Sum of 4 uniforms ~ normal
    float s = 0;
    for (int i = 0; i < 4; i++) {
        rng_ = rng_ * 1664525u + 1013904223u;
        s += (rng_ >> 8) / float(1 << 24) - 0.5f;
    }
    return s * sigma * 1.73f;
}

void SimBoard::setMotorPower(Side s, float w) {
    if (s == Side::Port) { boat->wPort = w; boat->brakeP = false; }
    else { boat->wStbd = w; boat->brakeS = false; }
}
void SimBoard::brake(Side s) {
    if (s == Side::Port) { boat->wPort = 0; boat->brakeP = true; }
    else { boat->wStbd = 0; boat->brakeS = true; }
}

MotorTelemetry SimBoard::motor(Side s) {
    MotorTelemetry t;
    float w = s == Side::Port ? boat->wPort : boat->wStbd;
    t.rpm = (w >= 0 ? 1 : -1) * 5000.0f * cbrtf(fabsf(w) / 4.0f);
    t.current_a = Propulsion::expectedCurrent(t.rpm) * (s == Side::Port ? boat->clogPort : 1.0f);
    t.esc_temp_c = 38;
    return t;
}

ImuSample SimBoard::imu() {
    ImuSample s;
    s.valid = true;
    s.roll_deg = boat->roll + noise(0.3f);
    s.pitch_deg = noise(0.3f);
    s.yaw_rate_dps = boat->r + noise(0.2f);
    s.mag_heading_deg = wrap360(boat->hdg + 1.5f + noise(1.0f));  // small residual deviation
    return s;
}

GnssFix SimBoard::gnss() {
    if (boat->gnssOutFrom && g_ms >= boat->gnssOutFrom && g_ms < boat->gnssOutTo) {
        GnssFix f; f.valid = false; return f;
    }
    if (!lastFixMs_ || g_ms - lastFixMs_ >= 1000) {  // 1 Hz receiver
        lastFixMs_ = g_ms;
        Vec2 p = boat->p + Vec2{noise(0.35f), noise(0.35f)};
        double lat, lon;
        g_frame.toGeo(p, &lat, &lon);
        lastFix_.valid = true;
        lastFix_.lat_deg = lat;
        lastFix_.lon_deg = lon;
        lastFix_.hdop = 0.9f;
        lastFix_.sats = 14;
        Vec2 vel = fromBearing(boat->hdg, boat->v) + g_world.current;
        lastFix_.sog_ms = norm(vel);
        lastFix_.cog_deg = bearingOf(vel);
        lastFix_.utc = g_utc0 + g_ms / 1000;
    }
    return lastFix_;
}

bool SimBoard::startSonar(SonarId sid) {
    if (activeSonar_ >= 0 || activeUltra_ >= 0) return false;  // one transducer at a time
    activeSonar_ = int(sid);
    pingStart_ = g_ms;
    return true;
}

static void sortEchoes(PingResult& r) {
    for (int i = 1; i < r.n; i++)
        for (int j = i; j > 0 && r.echoes[j - 1].range_m > r.echoes[j].range_m; j--) {
            Echo t = r.echoes[j]; r.echoes[j] = r.echoes[j - 1]; r.echoes[j - 1] = t;
        }
}

PingResult SimBoard::pollSonar(SonarId sid) {
    PingResult r;
    if (activeSonar_ != int(sid) || g_ms - pingStart_ < 6) return r;
    activeSonar_ = -1;
    r.done = true;
    Vec2 bow = boat->p + fromBearing(boat->hdg, 0.30f);
    float D = g_world.depthAt(bow);
    if (sid == SonarId::Forward) {
        for (auto& c : g_world.roots) {
            Vec2 d = c.c - bow;
            float rng = norm(d) - c.r;
            float off = fabsf(wrap180(bearingOf(d) - boat->hdg));
            if (rng > 0.15f && rng < 4.0f && off < 10.75f && r.n < 5) r.echoes[r.n++] = {rng, 20};
        }
        FlsGate g = flsGate(D, 0);
        if (g.bedRangeM < 4 && r.n < 6) r.echoes[r.n++] = {g.bedRangeM, 8};
        if (g.surfRangeM < 4 && r.n < 6) r.echoes[r.n++] = {g.surfRangeM, 5};
        sortEchoes(r);
    } else {
        float below = D - 0.0762f;
        float slant = below / sinf(deg2rad(45));
        if (slant > 0.10f) r.echoes[r.n++] = {slant, 15};  // under 0.10 m = blind zone, no echo
    }
    return r;
}

bool SimBoard::startUltrasonic(uint8_t i) {
    if (activeSonar_ >= 0 || activeUltra_ >= 0) return false;
    activeUltra_ = i;
    pingStart_ = g_ms;
    return true;
}

PingResult SimBoard::pollUltrasonic(uint8_t i) {
    PingResult r;
    if (activeUltra_ != int(i) || g_ms - pingStart_ < 25) return r;
    activeUltra_ = -1;
    r.done = true;
    float brg = boat->hdg + ultraMountBearing(i);
    float best = 99;
    for (auto& c : g_world.branches) {
        Vec2 d = c.c - boat->p;
        float rng = norm(d) - c.r - 0.2f;
        float off = fabsf(wrap180(bearingOf(d) - brg));
        if (rng > 0.25f && rng < 4.5f && off < 15 && rng < best) best = rng;
    }
    if (best < 99) r.echoes[r.n++] = {best, 10};
    return r;
}

OpticRaw SimBoard::readOptics() {
    OpticRaw o;
    o.valid = true;
    Vec2 hood = boat->p + fromBearing(boat->hdg, 0.31f);
    float sun = 3000 + noise(30);
    o.ch415 = uint16_t(sun);
    o.ch445 = uint16_t(sun * 1.1f);
    o.ch680 = uint16_t(sun * 0.8f);
    if (uv_) {
        float blue = 200, red = 100;
        const World& w = g_world;
        if (w.slick.r > 0 && g_ms >= w.slickFromMs && norm(hood - w.slick.c) < w.slick.r) { blue = 1400; red = 150; }
        if (w.algae.r > 0 && norm(hood - w.algae.c) < w.algae.r) { blue = 300; red = 700; }
        o.ch415 = uint16_t(o.ch415 + blue + noise(15));
        o.ch445 = uint16_t(o.ch445 + blue + noise(15));
        o.ch680 = uint16_t(o.ch680 + red + noise(10));
    }
    return o;
}

BatteryInfo SimBoard::battery() {
    BatteryInfo b;
    b.soc = boat->soc;
    b.voltage = 12.8f + boat->soc * 0.6f;
    b.cell_temp_c = 32;
    b.charge_w = 4.0f;
    return b;
}

BayEnv SimBoard::bay() {
    BayEnv e;
    e.valid = true;
    e.temp_c = 34;
    e.pressure_kpa = 101.3f;
    e.humidity_pct = 18;
    return e;
}

bool SimBoard::radioSend(const uint8_t* d, size_t n) {
    if (int32_t(g_ms - radio.busyUntil) < 0) return false;
    uint32_t at = loraAirtimeMs(n);
    radio.busyUntil = g_ms + at;
    g_medium.transmit(&radio, d, n, at);
    return true;
}

int SimBoard::radioReceive(uint8_t* buf, size_t max, int16_t* rssi) {
    if (radio.inbox.empty()) return 0;
    auto f = radio.inbox.front();
    radio.inbox.pop_front();
    if (f.size() > max) return 0;
    memcpy(buf, f.data(), f.size());
    *rssi = -90;
    return int(f.size());
}

bool SimBoard::storeSave(const char* key, const void* data, size_t len) {
    auto p = static_cast<const uint8_t*>(data);
    store[key] = std::vector<uint8_t>(p, p + len);
    return true;
}

size_t SimBoard::storeLoad(const char* key, void* data, size_t max) {
    auto it = store.find(key);
    if (it == store.end() || it->second.size() > max) return 0;
    memcpy(data, it->second.data(), it->second.size());
    return it->second.size();
}

void SimBoard::networkKey(uint8_t key[16]) {
    for (int i = 0; i < 16; i++) key[i] = uint8_t(0x30 + i);  // test key only
}

void SimBoard::log(const char* fmt, ...) {
    if (quiet) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    printf("%6.1f min  boat %u  %s\n", g_ms / 60000.0, id, buf);
}

}  // namespace sim
