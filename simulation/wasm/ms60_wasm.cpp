// MS-60 firmware -> WebAssembly bridge for the 3D simulation.
//
// This file is new. It does not change any firmware file: it compiles the
// firmware core (src/core/*.cpp) unchanged, plus the desktop simulator's
// radio medium and gateway (sim/sim_world.cpp, sim/gateway.cpp), and adds
// WasmBoard: an implementation of ms60::Board whose sensors are read from
// the browser's 3D world and whose motor commands drive the browser's
// physics. Nothing here decides what the boat does; Boat::loop() does.
//
// Telemetry only: private members are opened for reading so the HUD can show
// the firmware's internal state (avoid phase, purge count, verify legs ...).
// That changes access, not layout or behaviour.
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <deque>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>
#include <emscripten.h>

#define private public
#define protected public
#include "../../ms60-firmware/src/core/boat.h"
#include "../../ms60-firmware/src/core/propulsion.h"
#include "../../ms60-firmware/src/core/sensing.h"
#include "../../ms60-firmware/sim/gateway.h"
#include "../../ms60-firmware/sim/sim_world.h"
#undef private
#undef protected

using namespace ms60;
using namespace sim;

// ---------------------------------------------------------------- JS hooks
// kind 0: forward sonar, nearest obstacle range from the transducer (m, -1 none)
// kind 1: water depth under the forward sonar (m)
// kind 2: water depth under the 45 deg depth sonar (m)
// kind 3/4/5: oil / algae / sun-glint coverage under the optics hood (0..1)
// kind 6: forward sonar bed return, range where the beam's lower edge meets the bed (m, -1 none)
// kind 10+i: air ultrasonic i range (m, -1 none), firmware order
EM_JS(double, js_sense, (int kind), { return Module.ms60Sense(kind); });
EM_JS(void, js_log, (int src, const char* s), { Module.ms60Log(src, UTF8ToString(s)); });

// Truth written by JS before every step (world frame: x east, y north).
enum {
    T_X, T_Y, T_HDG, T_RATE, T_ROLL, T_PITCH, T_SOG, T_COG, T_SOC, T_CHARGE_W, T_CELL_C,
    T_ESC_P, T_ESC_S, T_CLOG_P, T_CLOG_S, T_LEAK, T_RH, T_GNSS_OK, T_HDOP, T_ECHO_PITCH, T_N
};
static float T[32];
static float O[96];

// Physical depth-sonar blind zone. The ESP32 board passes FLS_MIN_RANGE_M
// (0.15 m) to detectEchoes for both sonars; JS may override it.
static float g_blind = cfg::FLS_MIN_RANGE_M;

class WasmBoard : public Board {
public:
    std::map<std::string, std::vector<uint8_t>> store;
    RadioNode radio;
    float w[2] = {0, 0};
    bool brk[2] = {false, false};
    bool uv = false, beacon = false;
    int glintDark = 0;   // LED-off samples above 80 % FS handed to the firmware
    int activeSonar = -1, activeUltra = -1;
    uint32_t pingStart = 0;
    GnssFix fix;
    uint32_t fixMs = 0;
    float ex = 0, ey = 0;  // slow GNSS error (Gauss-Markov)
    uint32_t rng = 0x2468ace1u;

    WasmBoard() { radio.pos = [] { return Vec2{T[T_X], T[T_Y]}; }; }
    void reset() {
        store.clear(); radio.inbox.clear(); radio.busyUntil = 0;
        w[0] = w[1] = 0; brk[0] = brk[1] = false; uv = beacon = false; glintDark = 0;
        activeSonar = activeUltra = -1; fix = GnssFix{}; fixMs = 0; ex = ey = 0; rng = 0x2468ace1u;
    }
    float noise(float sigma) {
        float s = 0;
        for (int i = 0; i < 4; i++) { rng = rng * 1664525u + 1013904223u; s += (rng >> 8) / float(1 << 24) - 0.5f; }
        return s * sigma * 1.73f;
    }

    uint32_t millis() override { return g_ms; }
    void setMotorPower(Side s, float watts) override { w[int(s)] = watts; brk[int(s)] = false; }
    void brake(Side s) override { w[int(s)] = 0; brk[int(s)] = true; }
    MotorTelemetry motor(Side s) override {
        MotorTelemetry t;
        int i = int(s);
        t.rpm = (w[i] >= 0 ? 1 : -1) * 5000.0f * cbrtf(fabsf(w[i]) / 4.0f);
        t.current_a = Propulsion::expectedCurrent(t.rpm) * (i == 0 ? T[T_CLOG_P] : T[T_CLOG_S]);
        t.esc_temp_c = i == 0 ? T[T_ESC_P] : T[T_ESC_S];
        return t;
    }
    ImuSample imu() override {
        ImuSample s;
        s.valid = true;
        s.roll_deg = T[T_ROLL] + noise(0.3f);
        s.pitch_deg = T[T_PITCH] + noise(0.3f);
        s.yaw_rate_dps = T[T_RATE] + noise(0.2f);
        s.mag_heading_deg = wrap360(T[T_HDG] + noise(1.0f));
        return s;
    }
    GnssFix gnss() override {
        if (T[T_GNSS_OK] < 0.5f) { GnssFix f; return f; }
        if (!fixMs || g_ms - fixMs >= 200) {  // u-blox at 5 Hz, as on the ESP32 board
            float dt = fixMs ? (g_ms - fixMs) / 1000.0f : 0;
            fixMs = g_ms;
            const float tau = 20, sig = 0.25f;  // slow wander, not white noise
            float a = dt / tau;
            ex += -ex * a + noise(sig * sqrtf(2 * a));
            ey += -ey * a + noise(sig * sqrtf(2 * a));
            double lat, lon;
            g_frame.toGeo(Vec2{T[T_X] + ex, T[T_Y] + ey}, &lat, &lon);
            fix.valid = true;
            fix.lat_deg = lat; fix.lon_deg = lon;
            fix.hdop = T[T_HDOP]; fix.sats = 14;
            fix.sog_ms = T[T_SOG] + noise(0.01f);
            fix.cog_deg = wrap360(T[T_COG] + noise(2.0f));
            fix.utc = g_utc0 + g_ms / 1000;
        }
        return fix;
    }
    bool startSonar(SonarId id) override {
        if (activeSonar >= 0 || activeUltra >= 0) return false;
        activeSonar = int(id); pingStart = g_ms; return true;
    }
    static void sortEchoes(PingResult& r) {
        for (int i = 1; i < r.n; i++)
            for (int j = i; j > 0 && r.echoes[j - 1].range_m > r.echoes[j].range_m; j--) {
                Echo t = r.echoes[j]; r.echoes[j] = r.echoes[j - 1]; r.echoes[j - 1] = t;
            }
    }
    PingResult pollSonar(SonarId id) override {
        PingResult r;
        if (activeSonar != int(id) || g_ms - pingStart < 6) return r;
        activeSonar = -1;
        r.done = true;
        if (id == SonarId::Forward) {
            float rng = float(js_sense(0));
            if (rng >= cfg::FLS_MIN_RANGE_M && rng <= cfg::FLS_MAX_RANGE_M) r.echoes[r.n++] = {rng, 20};
            // Bed return: where the lower beam edge meets the real bed ahead
            // (the browser marches the ray over its bed). Surface return: where
            // the upper edge meets the surface, from T_ECHO_PITCH: the
            // wave-averaged trim (as the desktop simulator, pitch 0) or the
            // instantaneous pitch.
            float bed = float(js_sense(6));
            FlsGate g = flsGate(1.0f, T[T_ECHO_PITCH]);
            if (bed >= cfg::FLS_MIN_RANGE_M && bed < cfg::FLS_MAX_RANGE_M) r.echoes[r.n++] = {bed, 8};
            if (g.surfRangeM >= cfg::FLS_MIN_RANGE_M && g.surfRangeM < cfg::FLS_MAX_RANGE_M) r.echoes[r.n++] = {g.surfRangeM, 5};
            sortEchoes(r);
        } else {
            float D = float(js_sense(2));
            float slant = (D - 0.0762f) / sinf(deg2rad(45));
            if (slant >= g_blind && slant <= 3.0f) r.echoes[r.n++] = {slant, 15};
        }
        return r;
    }
    bool startUltrasonic(uint8_t i) override {
        if (activeSonar >= 0 || activeUltra >= 0) return false;
        activeUltra = i; pingStart = g_ms; return true;
    }
    PingResult pollUltrasonic(uint8_t i) override {
        PingResult r;
        if (activeUltra != int(i) || g_ms - pingStart < 25) return r;
        activeUltra = -1;
        r.done = true;
        float d = float(js_sense(10 + i));
        if (d >= cfg::ULTRA_MIN_M && d <= cfg::ULTRA_MAX_M) r.echoes[r.n++] = {d, 10};
        return r;
    }
    void setUvLed(bool on) override { uv = on; }
    OpticRaw readOptics() override {
        // Counts follow the desktop simulator: ~3000 ambient; with the UV LED
        // on, clean water adds 200 blue / 100 red, crude 1400 / 150, algae 300 / 700.
        OpticRaw o;
        o.valid = true;
        float oil = float(js_sense(3)), alg = float(js_sense(4)), glint = float(js_sense(5));
        float sun = 3000 + glint * 58000 + noise(30);
        o.ch415 = uint16_t(fminf(sun, 65535));
        o.ch445 = uint16_t(fminf(sun * 1.1f, 65535));
        o.ch680 = uint16_t(fminf(sun * 0.8f, 65535));
        if (!uv && o.ch445 > cfg::GLINT_FRACTION * o.full_scale) glintDark++;
        if (uv) {
            float blue = 200 + 1200 * oil + 100 * alg, red = 100 + 50 * oil + 600 * alg;
            o.ch415 = uint16_t(fminf(o.ch415 + blue + noise(15), 65535));
            o.ch445 = uint16_t(fminf(o.ch445 + blue + noise(15), 65535));
            o.ch680 = uint16_t(fminf(o.ch680 + red + noise(10), 65535));
        }
        return o;
    }
    BatteryInfo battery() override {
        BatteryInfo b;
        b.soc = T[T_SOC];
        b.voltage = 12.8f + b.soc * 0.6f;
        b.cell_temp_c = T[T_CELL_C];
        b.charge_w = T[T_CHARGE_W];
        return b;
    }
    void setChargeLimit(float) override {}
    void setPropulsionRail(bool) override {}
    void setSensorRail(bool) override {}
    BayEnv bay() override {
        BayEnv e;
        e.valid = true; e.temp_c = 34; e.pressure_kpa = 101.3f; e.humidity_pct = T[T_RH];
        return e;
    }
    bool leakDetected() override { return T[T_LEAK] > 0.5f; }
    void armBeacon() override { beacon = true; log("BEACON ARMED: position every 10 min on its own cell"); }
    bool radioSend(const uint8_t* d, size_t n) override {
        if (int32_t(g_ms - radio.busyUntil) < 0) return false;
        uint32_t at = loraAirtimeMs(n);
        radio.busyUntil = g_ms + at;
        g_medium.transmit(&radio, d, n, at);
        return true;
    }
    int radioReceive(uint8_t* buf, size_t max, int16_t* rssi) override {
        if (radio.inbox.empty()) return 0;
        auto f = radio.inbox.front();
        radio.inbox.pop_front();
        if (f.size() > max) return 0;
        memcpy(buf, f.data(), f.size());
        *rssi = -84;
        return int(f.size());
    }
    uint32_t radioAirtimeMs(size_t len) override { return loraAirtimeMs(len); }
    bool storeSave(const char* key, const void* data, size_t len) override {
        auto p = static_cast<const uint8_t*>(data);
        store[key] = std::vector<uint8_t>(p, p + len);
        return true;
    }
    size_t storeLoad(const char* key, void* data, size_t max) override {
        auto it = store.find(key);
        if (it == store.end() || it->second.size() > max) return 0;
        memcpy(data, it->second.data(), it->second.size());
        return it->second.size();
    }
    uint16_t nodeId() override { return 7; }
    void networkKey(uint8_t key[16]) override { for (int i = 0; i < 16; i++) key[i] = uint8_t(0x30 + i); }
    void log(const char* fmt, ...) override {
        char buf[256];
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(buf, sizeof buf, fmt, ap);
        va_end(ap);
        js_log(1, buf);
    }
};

static WasmBoard g_board;
static Boat* g_boat = nullptr;
static Gateway* g_gw = nullptr;
static Route g_route;
static float g_windMs = 2.5f, g_windFrom = 315;
static uint32_t g_lastWx = 0;

static Waypoint wpAt(float x, float y, uint8_t flags, uint8_t speed) {
    double lat, lon;
    g_frame.toGeo(Vec2{x, y}, &lat, &lon);
    Waypoint w{};
    w.lat_e7 = toE7(lat); w.lon_e7 = toE7(lon);
    w.flags = flags; w.speed_cms = speed;
    return w;
}

static Vec2 boatWorld(Vec2 local) {
    if (!g_boat || !g_boat->frame_.hasOrigin()) return local;
    double lat, lon;
    g_boat->frame_.toGeo(local, &lat, &lon);
    return g_frame.toLocal(lat, lon);
}

static void fillOut() {
    Boat& b = *g_boat;
    WasmBoard& d = g_board;
    for (int i = 0; i < 2; i++) {
        O[i] = d.brk[i] ? 0 : SpeedModel::thrustN(d.w[i]);
        O[2 + i] = d.w[i];
        O[4 + i] = d.brk[i];
    }
    O[6] = float(int(b.mode_));
    Vec2 p = boatWorld(b.nav_.position());
    O[7] = p.x; O[8] = p.y;
    O[9] = b.headingEst_.heading();
    O[10] = b.speedModel_.speed();
    O[11] = b.hazardStops_;
    O[12] = b.faults_;
    const SonarState& s = b.pings_.state();
    O[13] = s.waterDepthM; O[14] = s.nearestEchoM; O[15] = s.depthNoEcho; O[16] = s.flsValid;
    O[17] = d.beacon; O[18] = b.alerts_.pending(); O[19] = d.uv;
    O[20] = b.prop_.limping(); O[21] = b.prop_.purges_[0]; O[22] = b.prop_.disabled_[0];
    O[23] = b.prop_.purgeUntil_[0] ? 1 : 0; O[24] = b.prop_.overSince_[0] ? (g_ms - b.prop_.overSince_[0]) / 1000.0f : 0;
    O[25] = float(int(b.avoidPh_)); O[26] = float(int(b.verPh_)); O[27] = b.verHits_;
    for (int i = 0; i < 4; i++) O[28 + i] = b.verEdge_[i];
    Vec2 vc = boatWorld(b.verCentre_);
    O[32] = vc.x; O[33] = vc.y; O[34] = b.sosSent_;
    O[35] = float(int(b.capsize_.st_)); O[36] = b.capsize_.kicks(); O[37] = b.capsize_.kickSide();
    O[38] = b.lastReading_.valid ? float(int(b.lastReading_.cls)) : -1;
    O[39] = b.lastReading_.blue; O[40] = b.lastReading_.red; O[41] = b.lastReading_.ratio;
    O[42] = b.nav_.index(); O[43] = b.windMs_; O[44] = b.detourHdg_;
    O[45] = b.energy_.soc(); O[46] = b.energy_.patrolMinutesLeft();
    O[47] = g_gw->alertsReceived; O[48] = g_gw->sosReceived; O[49] = g_gw->eventsReceived; O[50] = float(g_medium.frames);
    O[51] = b.capsize_.motorsInhibited(); O[52] = b.pings_.ultraClearance(1, g_ms); O[53] = d.glintDark;
    MotorTelemetry mt = d.motor(Side::Port);
    O[54] = mt.current_a; O[55] = Propulsion::expectedCurrent(mt.rpm); O[56] = b.prop_.ramping_;
    O[57] = b.hazardTravel_; O[58] = b.hazardSpeed_; O[59] = s.hazardRangeM;
    O[60] = b.stuckTries_; O[61] = b.mesh_.dutyUsed(g_ms); O[62] = b.oil_.windowDirty();
    O[63] = g_ms; O[64] = b.lastAlertId_; O[65] = b.verLeg_;
    Vec2 h = boatWorld(b.hazardPos_); O[66] = h.x; O[67] = h.y;
    O[68] = b.prop_.applied_[0]; O[69] = b.prop_.applied_[1];
    O[70] = b.prop_.hot(); O[71] = s.ultraValid; O[72] = s.depthValid;
    O[73] = s.hazardHits; O[74] = s.lastHitRangeM;
}

extern "C" {

EMSCRIPTEN_KEEPALIVE float* ms60_truth() { return T; }
EMSCRIPTEN_KEEPALIVE float* ms60_out() { return O; }
EMSCRIPTEN_KEEPALIVE void ms60_set_blind(float m) { g_blind = m; }

// New world: clears the boat, the gateway, the radio channel and the flash.
EMSCRIPTEN_KEEPALIVE void ms60_reset(double lat0, double lon0, uint32_t utc0) {
    delete g_boat; g_boat = nullptr;
    delete g_gw; g_gw = nullptr;
    g_ms = 0;
    g_utc0 = utc0;
    g_frame.setOrigin(lat0, lon0);
    g_medium.air.clear();
    g_medium.frames = 0;
    g_board.reset();
    g_route = Route{};
    g_lastWx = 0;
}

// Route in world metres (x east, y north). Stored in flash as route A, as if
// the control centre had uploaded it before the run (FW-21 upload path is
// the same code; this just skips the minutes of LoRa airtime).
EMSCRIPTEN_KEEPALIVE void ms60_route_wp(float x, float y, int flags, int speedCms) {
    if (g_route.hdr.count < cfg::MAX_WAYPOINTS) g_route.wp[g_route.hdr.count++] = wpAt(x, y, uint8_t(flags), uint8_t(speedCms));
}
EMSCRIPTEN_KEEPALIVE void ms60_route_park(float x, float y, int flags) {
    if (g_route.hdr.park_count < cfg::MAX_PARK_POINTS) g_route.park[g_route.hdr.park_count++] = wpAt(x, y, uint8_t(flags), 0);
}
EMSCRIPTEN_KEEPALIVE void ms60_route_store(int loop, int version) {
    g_route.hdr.loop = uint8_t(loop);
    g_route.hdr.version = uint16_t(version);
    g_route.hdr.sector = 7;
    g_route.seal();
    g_board.storeSave("route_a", &g_route, sizeof g_route);
    uint8_t sel = 0;
    g_board.storeSave("route_sel", &sel, 1);
}

EMSCRIPTEN_KEEPALIVE void ms60_boot(float windMs, float windFrom) {
    g_boat = new Boat();
    g_gw = new Gateway();
    g_medium.nodes = {&g_gw->radio, &g_board.radio};
    g_windMs = windMs; g_windFrom = windFrom;
    g_gw->lastWeather_ = 1;  // the browser sends the weather beacon (below)
    g_boat->begin(&g_board, 1);
    fillOut();
}

// Control centre weather broadcast (FW-13 input). Sent on change and every 5 min.
EMSCRIPTEN_KEEPALIVE void ms60_weather(float windMs, float windFrom) {
    g_windMs = windMs; g_windFrom = windFrom;
    if (g_gw) { g_gw->sendWeather(windMs, windFrom); g_lastWx = g_ms ? g_ms : 1; }
}
EMSCRIPTEN_KEEPALIVE void ms60_command(int cmd, int param) {
    if (g_gw) g_gw->command(7, Cmd(cmd), uint16_t(g_ms / 1000), Vec2{}, uint16_t(param));
}

// Runs the firmware for ms milliseconds of simulated time, 1 ms per pass,
// exactly like sim_main.cpp: boat loop, gateway, radio delivery.
EMSCRIPTEN_KEEPALIVE void ms60_step(int ms) {
    if (!g_boat) return;
    for (int i = 0; i < ms; i++) {
        if (!g_lastWx || g_ms - g_lastWx >= 300000) { g_gw->sendWeather(g_windMs, g_windFrom); g_lastWx = g_ms ? g_ms : 1; }
        g_gw->lastWeather_ = g_ms ? g_ms : 1;
        g_boat->loop();
        g_gw->tick();
        g_medium.deliver();
        g_ms++;
    }
    fillOut();
}

EMSCRIPTEN_KEEPALIVE const char* ms60_mode_name(int m) { return Boat::modeName(BoatMode(m)); }

}  // extern "C"
