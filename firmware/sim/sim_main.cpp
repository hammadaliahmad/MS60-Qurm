// Runs the real firmware core on two simulated boats with a simulated
// gateway / control centre, through a scripted hour of patrol:
// route upload, oil slick, submerged root, overhanging branch, shallow
// mudflat, algae patch, GNSS outage, live route change, capsize, thruster
// clog and a bay leak.
//
//   ./ms60_sim [minutes] [track.csv]
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/core/boat.h"
#include "gateway.h"
#include "sim_world.h"

using namespace ms60;
using namespace sim;

static Waypoint wpAt(Vec2 p, uint8_t flags = 0, uint16_t loiter = 0, uint8_t speed = 0) {
    double lat, lon;
    g_frame.toGeo(p, &lat, &lon);
    Waypoint w{};
    w.lat_e7 = toE7(lat); w.lon_e7 = toE7(lon);
    w.flags = flags; w.loiter_s = loiter; w.speed_cms = speed;
    return w;
}

static Route makeLoop(uint16_t version, uint16_t sector, std::initializer_list<Vec2> pts, Vec2 park,
                      uint8_t lastFlags = 0) {
    Route r{};
    r.hdr.version = version; r.hdr.sector = sector; r.hdr.loop = 1;
    for (Vec2 p : pts) r.wp[r.hdr.count++] = wpAt(p);
    r.wp[r.hdr.count - 1].flags |= lastFlags;
    r.park[0] = wpAt(park, WP_SHELTER);
    r.hdr.park_count = 1;
    r.seal();
    return r;
}

int main(int argc, char** argv) {
    int minutes = argc > 1 ? atoi(argv[1]) : 60;
    const char* trackPath = argc > 2 ? argv[2] : nullptr;
    FILE* track = trackPath ? fopen(trackPath, "w") : nullptr;
    if (track) fprintf(track, "t_s,boat,x,y,heading,speed,mode\n");

    // Marawah, Al Dhafra (illustrative creek position).
    g_frame.setOrigin(24.2900, 53.3000);
    g_utc0 = 1797300000;  // 15 Dec 2026, 06:00 UAE

    // ---- world
    g_world.roots = {{{40, 10.3f}, 0.10f}};               // submerged root on sector A's south leg
    g_world.branches = {{{100, 50.0f}, 0.15f}};           // low branch on sector A's north leg
    g_world.shallows = {{{250, 41.0f}, 5.0f}};            // mudflat on sector B's north leg
    g_world.slick = {{80, 50}, 4.0f};
    g_world.slickFromMs = 8 * 60000;
    g_world.algae = {{225, 0}, 3.0f};
    g_medium.rangeM = 220;

    // ---- boats
    SimBoat sb[2];
    sb[0].p = {10, 5};   sb[0].hdg = 90;
    sb[1].p = {190, 0};  sb[1].hdg = 90;
    sb[0].gnssOutFrom = 20 * 60000; sb[0].gnssOutTo = 20 * 60000 + 35000;
    sb[1].invertFrom = 35 * 60000;  sb[1].invertTo = 35 * 60000 + 25000;
    sb[1].leakAt = 55 * 60000;
    SimBoard bd1(1, &sb[0]), bd2(2, &sb[1]);
    SimBoard* boards[2] = {&bd1, &bd2};
    Boat boats[2];
    Gateway gw;
    g_medium.nodes = {&gw.radio, &bd1.radio, &bd2.radio};
    for (int i = 0; i < 2; i++) boats[i].begin(boards[i], 1);

    Route rA = makeLoop(1, 1, {{20, 10}, {140, 10}, {140, 50}, {20, 50}}, {10, 5});
    Route rB = makeLoop(1, 2, {{200, 0}, {300, 0}, {300, 40}, {200, 40}}, {190, 0});
    Route rB2 = makeLoop(2, 2, {{200, 0}, {320, 0}, {320, 60}, {200, 60}}, {190, 0});

    MsgTide tide{};
    tide.n = 3;
    tide.ev[0] = {g_utc0 - 4 * 3600, 30, 0};
    tide.ev[1] = {g_utc0 + 2 * 3600, 190, 1};
    tide.ev[2] = {g_utc0 + 8 * 3600 + 1200, 25, 0};

    bool sentRoutes = false, sentB2 = false, clogged = false;
    const uint32_t endMs = uint32_t(minutes) * 60000;
    for (g_ms = 0; g_ms < endMs; g_ms++) {
        if (g_ms == 2000) gw.sendTide(tide);
        if (g_ms == 3000 && !sentRoutes) { gw.uploadRoute(1, rA, true); gw.uploadRoute(2, rB, true); sentRoutes = true; }
        if (g_ms == 25 * 60000 && !sentB2) { gw.uploadRoute(2, rB2, false); sentB2 = true; }
        if (g_ms == 40 * 60000 && !clogged) {
            sb[0].clogPort = 1.6f; clogged = true;
            printf("%6.1f min  WORLD  weed wraps boat 1's port intake\n", g_ms / 60000.0);
        }
        if (g_ms == 8 * 60000) printf("%6.1f min  WORLD  oil slick appears at (80, 50), r 4 m\n", g_ms / 60000.0);
        if (g_ms == 35 * 60000) printf("%6.1f min  WORLD  boat 2 knocked fully upside down for 25 s\n", g_ms / 60000.0);
        if (g_ms == 20 * 60000) printf("%6.1f min  WORLD  boat 1 loses GNSS for 35 s\n", g_ms / 60000.0);
        if (g_ms == 55 * 60000) printf("%6.1f min  WORLD  boat 2's lid seal leaks\n", g_ms / 60000.0);

        for (int i = 0; i < 2; i++) boats[i].loop();
        gw.tick();
        g_medium.deliver();
        if (g_ms % 5 == 0)
            for (auto& b : sb) b.step(0.005f);
        if (track && g_ms % 1000 == 0)
            for (int i = 0; i < 2; i++)
                fprintf(track, "%u,%d,%.2f,%.2f,%.1f,%.2f,%s\n", g_ms / 1000, i + 1, sb[i].p.x, sb[i].p.y, sb[i].hdg,
                        sb[i].v, Boat::modeName(boats[i].mode()));
    }
    if (track) fclose(track);

    printf("\n================ summary after %d min ================\n", minutes);
    for (int i = 0; i < 2; i++) {
        printf("boat %d: mode %s, distance %.0f m, collisions %d, hazard stops %u, route v%u, soc %.0f%%, "
               "faults 0x%04x, alerts still queued %u\n",
               i + 1, Boat::modeName(boats[i].mode()), sb[i].distance, sb[i].collisions, boats[i].hazardStops(),
               boats[i].route().hdr.version, sb[i].soc * 100, boats[i].faults(), boats[i].alerts().pending());
    }
    printf("control centre: %d alerts, %d confirmations, %d SOS, %d events; %llu radio frames on air\n",
           gw.alertsReceived, gw.confirmations, gw.sosReceived, gw.eventsReceived,
           (unsigned long long)g_medium.frames);
    int collisions = sb[0].collisions + sb[1].collisions;
    return collisions == 0 ? 0 : 1;
}
