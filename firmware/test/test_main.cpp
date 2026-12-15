// Unit tests for the firmware core. No framework needed: ./ms60_tests
#include <stdio.h>
#include <string.h>

#include "../sim/sim_world.h"
#include "../src/core/aes128.h"
#include "../src/core/alerts.h"
#include "../src/core/energy.h"
#include "../src/core/mesh.h"
#include "../src/core/oil.h"
#include "../src/core/protocol.h"
#include "../src/core/route.h"
#include "../src/core/safety.h"
#include "../src/core/sensing.h"

using namespace ms60;

static int g_fail = 0, g_pass = 0;
#define CHECK(c) do { if (c) g_pass++; else { g_fail++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, tol) CHECK(fabsf(float(a) - float(b)) <= (tol))

static const uint8_t KEY[16] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};

static void hex(const char* h, uint8_t* out) {
    for (size_t i = 0; h[2 * i]; i++) { unsigned v; sscanf(h + 2 * i, "%2x", &v); out[i] = uint8_t(v); }
}

static void testAes() {
    uint8_t k[16], pt[16], ct[16], want[16];
    hex("000102030405060708090a0b0c0d0e0f", k);           // FIPS-197 appendix C.1
    hex("00112233445566778899aabbccddeeff", pt);
    hex("69c4e0d86a7b0430d8cdb78070b4c55a", want);
    Aes128(k).encryptBlock(pt, ct);
    CHECK(memcmp(ct, want, 16) == 0);
    // RFC 4493 AES-CMAC examples 1-4
    uint8_t ck[16], msg[64], tag[16];
    hex("2b7e151628aed2a6abf7158809cf4f3c", ck);
    hex("6bc1bee22e409f96e93d7e117393172aae2d8a571e03ac9c9eb76fac45af8e5130c81c46a35ce411"
        "e5fbc1191a0a52eff69f2445df4f9b17ad2b417be66c3710", msg);
    const char* tags[4] = {"bb1d6929e95937287fa37d129b756746", "070a16b46b4d4144f79bdd9dd04a287c",
                           "dfa66747de9ae63030ca32611497c827", "51f0bebf7e3b9d92fc49741779363cfe"};
    const size_t lens[4] = {0, 16, 40, 64};
    Aes128 a(ck);
    for (int i = 0; i < 4; i++) {
        a.cmac(msg, lens[i], tag);
        hex(tags[i], want);
        CHECK(memcmp(tag, want, 16) == 0);
    }
    // NIST SP 800-38A F.5.1 CTR-AES128 block 1
    uint8_t nonce[16], c1[16];
    hex("f0f1f2f3f4f5f6f7f8f9fafbfcfdfeff", nonce);
    hex("874d6191b620e3261bef6864990db6ce", want);
    a.ctr(nonce, msg, c1, 16);
    CHECK(memcmp(c1, want, 16) == 0);
}

static void testProtocol() {
    Frame f;
    f.net = 7; f.src = 12; f.dst = 0; f.seq = 999; f.ttl = 4; f.hops = 0; f.type = MsgType::Alert;
    MsgAlert a{};
    a.alert_id = 5; a.status = 2; a.lat_e7 = toE7(24.29); a.confidence_pct = 90;
    memcpy(f.payload, &a, sizeof a);
    f.len = sizeof a;
    uint8_t buf[cfg::MAX_FRAME];
    size_t n = encodeFrame(f, KEY, buf, sizeof buf);
    CHECK(n == FRAME_HDR + sizeof a + FRAME_MIC);
    CHECK(memcmp(&buf[FRAME_HDR], &a, sizeof a) != 0);  // payload is encrypted
    Frame g;
    CHECK(decodeFrame(buf, n, KEY, &g));
    MsgAlert b; memcpy(&b, g.payload, sizeof b);
    CHECK(g.src == 12 && g.seq == 999 && g.type == MsgType::Alert && b.alert_id == 5 && b.lat_e7 == a.lat_e7);
    // Relays may change ttl/hops without breaking the tag.
    setFrameTtl(buf, 3, 1);
    CHECK(decodeFrame(buf, n, KEY, &g) && g.ttl == 3 && g.hops == 1);
    // Any other change is rejected.
    buf[FRAME_HDR + 2] ^= 1;
    CHECK(!decodeFrame(buf, n, KEY, &g));
    buf[FRAME_HDR + 2] ^= 1;
    buf[4] ^= 1;  // destination
    CHECK(!decodeFrame(buf, n, KEY, &g));
    buf[4] ^= 1;
    uint8_t wrong[16] = {0};
    CHECK(!decodeFrame(buf, n, wrong, &g));
}

static void testRoute() {
    Route r{};
    r.hdr.version = 3; r.hdr.count = 20; r.hdr.loop = 1; r.hdr.park_count = 1;
    for (int i = 0; i < 20; i++) r.wp[i] = {toE7(24.29 + i * 1e-4), toE7(53.3), 40, 0, 0};
    r.park[0] = {toE7(24.28), toE7(53.29), 0, WP_SHELTER, 0};
    r.seal();
    CHECK(r.valid());

    RouteReceiver rx;
    CHECK(rx.begin(r.hdr));
    CHECK(rx.missingMask() == 0xF);  // 20 waypoints / 6 per chunk = 4 chunks
    rx.chunk(3, 0, &r.wp[0], 6, false);
    rx.chunk(3, 12, &r.wp[12], 6, false);
    rx.chunk(3, 0, r.park, 1, true);
    CHECK(rx.missingMask() == 0xA);  // chunks 1 and 3 missing
    CHECK(!rx.complete());
    rx.chunk(3, 6, &r.wp[6], 6, false);
    rx.chunk(3, 18, &r.wp[18], 2, false);
    CHECK(rx.complete());
    Route out{};
    CHECK(rx.commit(&out));
    CHECK(out.hdr.version == 3 && out.wp[19].lat_e7 == r.wp[19].lat_e7);

    // A corrupted waypoint fails the CRC and is not committed.
    CHECK(rx.begin(r.hdr));
    Waypoint bad[6];
    memcpy(bad, r.wp, sizeof bad);
    bad[2].lat_e7++;
    rx.chunk(3, 0, bad, 6, false);
    for (int c = 6; c < 20; c += 6) rx.chunk(3, c, &r.wp[c], c + 6 <= 20 ? 6 : 20 - c, false);
    rx.chunk(3, 0, r.park, 1, true);
    Route out2{};
    CHECK(!rx.commit(&out2));
    // Wrong version chunks are ignored.
    CHECK(rx.begin(r.hdr));
    CHECK(!rx.chunk(4, 0, r.wp, 6, false));
}

static void testFlsTable() {
    // Dossier "Forward sonar: range versus stopping" usable range column.
    NEAR(flsGate(0.12f, 0).usableM, 0.63f, 0.03f);
    NEAR(flsGate(0.15f, 0).usableM, 0.84f, 0.03f);
    NEAR(flsGate(0.20f, 0).usableM, 1.19f, 0.03f);
    NEAR(flsGate(0.30f, 0).usableM, 1.62f, 0.08f);
    CHECK(depthSpeedCap(0.11f) < 0);
    NEAR(depthSpeedCap(0.13f), 0.30f, 1e-4f);
    NEAR(depthSpeedCap(0.20f), 0.40f, 1e-4f);
}

static void testEchoDetect() {
    // 20 kHz envelope; target at 1.0 m in water = 1.3 ms = sample 26.
    uint16_t env[200];
    for (auto& e : env) e = 100;
    for (int i = 26; i < 30; i++) env[i] = 900;
    for (int i = 70; i < 74; i++) env[i] = 600;  // second echo at ~2.7 m
    Echo out[4];
    uint8_t n = detectEchoes(env, 200, 20000, 1540, 0.15f, 4.0f, 100, out, 4);
    CHECK(n == 2);
    NEAR(out[0].range_m, 1.0f, 0.05f);
    NEAR(out[1].range_m, 2.70f, 0.05f);
}

static void testObstacleGrid() {
    ObstacleGrid g;
    g.reset({0, 0});
    g.mark({0, 2}, 1000);
    CHECK(g.corridor({0, 0}, 0, 3, 0.3f, 1000) > 0.9f);    // dead ahead (north)
    CHECK(g.corridor({0, 0}, 90, 3, 0.3f, 1000) == 0);     // east is clear
    float h;
    CHECK(g.bestHeading({0, 0}, 0, 3, 0.3f, 1000, &h) && fabsf(wrap180(h)) >= 10);
    // Fades over 10 minutes (FW-8).
    CHECK(g.corridor({0, 0}, 0, 3, 0.3f, 1000 + 300000) < 0.6f);
    CHECK(g.corridor({0, 0}, 0, 3, 0.3f, 1000 + 601000) == 0);
}

static void testOil() {
    OilSensor s;
    CHECK(s.classify(200, 100) == OilStatus::Clean);
    CHECK(s.classify(1400, 150) == OilStatus::Suspected);   // high blue, low red
    CHECK(s.classify(300, 700) == OilStatus::AlgaeBloom);    // high red
    OilAlertLogic l;
    OilReading r; r.valid = true; r.cls = OilStatus::Suspected;
    uint32_t t = 1000;
    auto d = l.feed(r, {0, 0}, t);
    CHECK(d.raise && d.status == OilStatus::Suspected);      // FW-23: out at once
    d = l.feed(r, {0, 0}, t += 1000);
    CHECK(!d.raise);
    d = l.feed(r, {0, 0}, t += 1000);
    CHECK(!d.raise && d.status == OilStatus::Suspected);     // 3 hits but no repeat pass yet
    r.cls = OilStatus::Clean;
    l.feed(r, {0, 0}, t += 1000);
    // Next pass 15 min later, 5 m away: 3 consecutive hits -> HIGH.
    r.cls = OilStatus::Suspected;
    t += 15 * 60000;
    l.feed(r, {5, 0}, t);
    l.feed(r, {5, 0}, t += 1000);
    d = l.feed(r, {5, 0}, t += 1000);
    CHECK(d.raise && d.status == OilStatus::High && d.confidence >= 90);
    NEAR(hoodHeight(0, 0), 0.16f, 1e-4f);
    CHECK(hoodHeight(-10, 0) < cfg::HOOD_MIN_M);              // bow down 10 deg: window too close
}

static void testDrift() {
    DriftEstimator d;
    float dir, sp;
    d.add({0, 0}, 0);
    d.add({10, 0}, 10 * 60000);
    CHECK(!d.estimate(&dir, &sp));                            // only 2 detections
    d.add({20, 0}, 20 * 60000);
    CHECK(!d.estimate(&dir, &sp));                            // span < 30 min
    d.add({30, 0}, 30 * 60000);
    CHECK(d.estimate(&dir, &sp));
    NEAR(dir, 90, 0.5f);                                      // drifting east
    NEAR(sp, 30.0f / 1800, 1e-4f);
}

static void testCapsize() {
    CapsizeMonitor c;
    ImuSample s; s.valid = true; s.roll_deg = 178;
    uint32_t t = 0;
    for (; t < 1900; t += 20) c.update(s, t);
    CHECK(!c.motorsInhibited());                              // not yet 2 s
    for (; t < 2100; t += 20) c.update(s, t);
    CHECK(c.motorsInhibited() && c.justCapsized());           // motors off after 2 s
    bool kicked = false;
    for (; t < 21000; t += 20) { c.update(s, t); kicked |= c.kickSide() >= 0; }
    CHECK(kicked);                                            // kick at 20 s
    s.roll_deg = 3;
    for (; t < 30000; t += 20) c.update(s, t);
    CHECK(c.motorsInhibited());                               // upright < 10 s: still waiting
    for (; t < 32000; t += 20) c.update(s, t);
    CHECK(!c.motorsInhibited() && c.justRighted());
}

// Minimal board for the store-backed modules.
struct NullBoard : sim::SimBoard {
    NullBoard() : sim::SimBoard(9, &boat_) { quiet = true; }
    sim::SimBoat boat_;
};

static void testAlertStore() {
    NullBoard b;
    AlertStore s;
    s.begin(&b);
    MsgAlert a{};
    a.status = uint8_t(OilStatus::Suspected);
    uint32_t t = 0;
    uint16_t id = s.add(a, t);
    MsgAlert out;
    CHECK(s.due(t, &out) && out.alert_id == id);              // sent at once
    CHECK(!s.due(t + 59000, &out));
    CHECK(s.due(t + 60000, &out));                            // retry after 1 min
    CHECK(!s.due(t + 60000 + 119000, &out));
    CHECK(s.due(t + 60000 + 120000, &out));                   // then 2 min
    // Survives a reboot (stays in flash until acknowledged).
    AlertStore s2;
    s2.begin(&b);
    CHECK(s2.pending() == 1);
    CHECK(s2.addConfirmation(id, OilStatus::Suspected));
    CHECK(s2.due(t, &out) && out.status == uint8_t(OilStatus::High) && out.confirmed_by == 1);
    CHECK(s2.ack(id) && s2.pending() == 0);
    AlertStore s3;
    s3.begin(&b);
    CHECK(s3.pending() == 0);
}

static void testTide() {
    TideTable tt;
    MsgTide m{};
    m.n = 2;
    m.ev[0] = {1000, 20, 0};
    m.ev[1] = {1000 + 6 * 3600, 180, 1};
    tt.set(m);
    NEAR(tt.heightCm(1000), 20, 0.1f);
    NEAR(tt.heightCm(1000 + 3 * 3600), 100, 0.5f);
    CHECK(!tt.patrolWindow(1000 + 3600));
    CHECK(tt.patrolWindow(1000 + 4 * 3600));
    CHECK(tt.phase(1000 + 3 * 3600) == 1);
}

static void testDutyCycle() {
    sim::g_ms = 0;
    NullBoard b;
    sim::g_medium.nodes = {&b.radio};
    Mesh m;
    m.begin(&b, 1, nullptr);
    uint8_t p[60] = {0};
    // Each 74-byte frame at SF9 is ~0.27 s; the 1 % budget is 36 s/h.
    int sent = 0;
    for (sim::g_ms = 0; sim::g_ms < 3600000; sim::g_ms += 50) {
        if (m.queued() < 2) m.send(0, MsgType::Status, p, sizeof p);
        uint32_t before = m.airtimeLastHourMs(sim::g_ms);
        m.tick(sim::g_ms);
        if (m.airtimeLastHourMs(sim::g_ms) > before) sent++;
    }
    CHECK(m.airtimeLastHourMs(sim::g_ms - 1) <= 36000);
    CHECK(sent > 50);
    sim::g_medium.nodes.clear();
}

int main() {
    testAes();
    testProtocol();
    testRoute();
    testFlsTable();
    testEchoDetect();
    testObstacleGrid();
    testOil();
    testDrift();
    testCapsize();
    testAlertStore();
    testTide();
    testDutyCycle();
    printf("%d checks passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
