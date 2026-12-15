#include "gateway.h"

#include <algorithm>

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "../src/core/boat.h"

namespace sim {

Gateway::Gateway() {
    for (int i = 0; i < 16; i++) key_[i] = uint8_t(0x30 + i);
    radio.pos = [this] { return pos; };
}

void Gateway::say(const char* fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    printf("%6.1f min  CONTROL %s\n", g_ms / 60000.0, buf);
    log.push_back(buf);
}

void Gateway::send(uint16_t dst, MsgType t, const void* p, uint8_t len) {
    Frame f;
    f.net = 1; f.src = cfg::GATEWAY_ADDR; f.dst = dst; f.seq = seq_++; f.ttl = cfg::MESH_TTL; f.type = t; f.len = len;
    memcpy(f.payload, p, len);
    uint8_t buf[cfg::MAX_FRAME];
    size_t n = encodeFrame(f, key_, buf, sizeof buf);
    seen_.insert(uint32_t(f.src) << 16 | f.seq);
    if (n) txq_.push_back(std::vector<uint8_t>(buf, buf + n));
}

void Gateway::uploadRoute(uint16_t boat, const Route& r, bool now) {
    uploads_[boat] = {r, now, 0, 0, 0, 0};
    say("upload route v%u (%u waypoints, %u park points) to boat %u", r.hdr.version, r.hdr.count,
        r.hdr.park_count, boat);
}

void Gateway::sendTide(const MsgTide& t) { send(cfg::BROADCAST_ADDR, MsgType::Tide, &t, uint8_t(1 + t.n * sizeof(TideEvent))); }

void Gateway::sendWeather(float w, float from) {
    MsgWeather m{uint8_t(w * 10), uint16_t(from)};
    send(cfg::BROADCAST_ADDR, MsgType::Weather, &m, sizeof m);
}

void Gateway::command(uint16_t boat, Cmd c, uint16_t id, Vec2 at, uint16_t param) {
    MsgCommand m{};
    m.cmd = uint8_t(c);
    m.cmd_id = id;
    double lat, lon;
    g_frame.toGeo(at, &lat, &lon);
    m.lat_e7 = toE7(lat);
    m.lon_e7 = toE7(lon);
    m.param = param;
    send(boat, MsgType::Command, &m, sizeof m);
}

void Gateway::pumpUploads() {
    for (auto& [boat, u] : uploads_) {
        if (u.stage == 3) continue;
        if (u.lastMs && g_ms - u.lastMs < 20000) continue;  // wait for the boat's answer
        if (u.tries++ > 8) { say("route upload to boat %u failed", boat); u.stage = 3; continue; }
        u.lastMs = g_ms;
        if (u.stage == 0) {
            MsgRouteBegin b{u.r.hdr};
            send(boat, MsgType::RouteBegin, &b, sizeof b);
            u.missing = ~0ULL;
            u.stage = 1;
        }
        if (u.stage == 1) {
            uint16_t chunks = (u.r.hdr.count + cfg::WAYPOINTS_PER_CHUNK - 1) / cfg::WAYPOINTS_PER_CHUNK;
            for (uint16_t c = 0; c < chunks; c++) {
                if (!(u.missing >> c & 1)) continue;
                uint8_t buf[MAX_PAYLOAD];
                MsgRouteChunkHdr h{u.r.hdr.version, uint16_t(c * cfg::WAYPOINTS_PER_CHUNK), 0, 0};
                h.n = uint8_t(std::min<int>(cfg::WAYPOINTS_PER_CHUNK, u.r.hdr.count - h.first));
                memcpy(buf, &h, sizeof h);
                memcpy(buf + sizeof h, &u.r.wp[h.first], h.n * sizeof(Waypoint));
                send(boat, MsgType::RouteChunk, buf, uint8_t(sizeof h + h.n * sizeof(Waypoint)));
            }
            if (u.r.hdr.park_count) {
                uint8_t buf[MAX_PAYLOAD];
                MsgRouteChunkHdr h{u.r.hdr.version, 0, 1, u.r.hdr.park_count};
                memcpy(buf, &h, sizeof h);
                memcpy(buf + sizeof h, u.r.park, h.n * sizeof(Waypoint));
                send(boat, MsgType::RouteChunk, buf, uint8_t(sizeof h + h.n * sizeof(Waypoint)));
            }
            MsgRouteCommit c{u.r.hdr.version, uint8_t(u.now)};
            send(boat, MsgType::RouteCommit, &c, sizeof c);
        }
    }
}

void Gateway::onFrame(const Frame& f) {
    switch (f.type) {
        case MsgType::Status: {
            MsgStatus s; memcpy(&s, f.payload, sizeof s);
            lastStatus[f.src] = s;
            boatPos[f.src] = g_frame.toLocal(fromE7(s.lat_e7), fromE7(s.lon_e7));
            say("status boat %u via %u hop(s): %s, soc %u%%, route v%u wp %u, faults 0x%04x, %u alerts queued", f.src,
                f.hops, ms60::Boat::modeName(BoatMode(s.mode)), s.soc_pct, s.route_version, s.wp_index, s.faults, s.pending_alerts);
            break;
        }
        case MsgType::Alert: {
            MsgAlert a; memcpy(&a, f.payload, sizeof a);
            alertsReceived++;
            const char* st[] = {"CLEAN", "OIL SUSPECTED", "HIGH CONFIDENCE", "ALGAE_BLOOM"};
            Vec2 p = g_frame.toLocal(fromE7(a.lat_e7), fromE7(a.lon_e7));
            say("ALERT from boat %u #%u: %s %u%% at %.5f,%.5f (local %.1f,%.1f) ratio %.2f edge %u m confirmed_by %u",
                f.src, a.alert_id, st[a.status & 3], a.confidence_pct, fromE7(a.lat_e7), fromE7(a.lon_e7), p.x, p.y,
                a.ratio_e3 / 1000.0, a.edge_radius_m, a.confirmed_by);
            MsgAlertAck ack{a.alert_id};
            send(f.src, MsgType::AlertAck, &ack, sizeof ack);
            // FW-23: ask the nearest other boat to confirm a single-boat suspicion.
            uint32_t key = uint32_t(f.src) << 16 | a.alert_id;
            // One incident per 30 m: later alerts near a known incident update it.
            bool known = false;
            for (auto& ip : incidents_) known |= norm(ip - p) < 30;
            if (!known && (a.status == uint8_t(OilStatus::Suspected) || a.status == uint8_t(OilStatus::High)))
                incidents_.push_back(p);
            if (!known && a.status == uint8_t(OilStatus::Suspected) && !verifyRequested_.count(key)) {
                verifyRequested_.insert(key);
                uint16_t best = 0; float bd = 1e9f;
                for (auto& [id, bp] : boatPos)
                    if (id != f.src && norm(bp - p) < bd) { bd = norm(bp - p); best = id; }
                if (best) {
                    say("asking boat %u (%.0f m away) to confirm boat %u's alert #%u", best, bd, f.src, a.alert_id);
                    command(best, Cmd::GoToVerify, a.alert_id, p, f.src);
                }
            }
            break;
        }
        case MsgType::Sos: {
            MsgSos s; memcpy(&s, f.payload, sizeof s);
            sosReceived++;
            say("SOS %u/3 from boat %u: %s at %.5f,%.5f", s.repeat, f.src, s.reason == 1 ? "LEAK" : "HUMIDITY JUMP",
                fromE7(s.lat_e7), fromE7(s.lon_e7));
            break;
        }
        case MsgType::Event: {
            MsgEvent e; memcpy(&e, f.payload, sizeof e);
            eventsReceived++;
            static const char* names[] = {"?", "CAPSIZED", "RIGHTED", "CLOG_PURGE", "CLOG_FAILED", "STUCK", "OVERHEAT",
                                          "SERVICE_VENT", "SERVICE_DESICCANT", "WINDOW_DIRTY", "HAZARD_STOP",
                                          "GNSS_LOST", "ROUTE_ACTIVATED", "LOW_BATTERY"};
            say("event from boat %u: %s (%u)", f.src, e.code < 14 ? names[e.code] : "?", e.detail);
            break;
        }
        case MsgType::RouteStatus: {
            MsgRouteStatus s; memcpy(&s, f.payload, sizeof s);
            auto it = uploads_.find(f.src);
            if (it == uploads_.end()) break;
            Upload& u = it->second;
            if (s.state == 2 && s.version == u.r.hdr.version) { u.stage = 3; say("boat %u running route v%u", f.src, s.version); }
            else if (s.state == 1 && s.version == u.r.hdr.version) { u.stage = 3; say("boat %u stored route v%u, switches at its next waypoint", f.src, s.version); }
            else if (s.state == 0) { u.missing = s.missing; u.lastMs = 0; say("boat %u missing chunks 0x%llx, resending", f.src, (unsigned long long)s.missing); }
            else if (s.state == 3) { u.stage = 0; u.lastMs = 0; }
            break;
        }
        case MsgType::Confirm: {
            MsgConfirm c; memcpy(&c, f.payload, sizeof c);
            confirmations++;
            const char* st[] = {"CLEAN", "OIL SUSPECTED", "HIGH CONFIDENCE", "ALGAE_BLOOM"};
            say("boat %u confirmation for boat %u alert #%u: %s", f.src, c.orig_node, c.orig_alert, st[c.status & 3]);
            if (c.status == uint8_t(OilStatus::Suspected) || c.status == uint8_t(OilStatus::High))
                say("incident at boat %u alert #%u upgraded to HIGH CONFIDENCE (two boats agree)", c.orig_node, c.orig_alert);
            send(c.orig_node, MsgType::Confirm, &c, sizeof c);  // upgrades the alert if still queued
            break;
        }
        case MsgType::CommandAck: {
            MsgCommandAck a; memcpy(&a, f.payload, sizeof a);
            say("boat %u %s command %u", f.src, a.accepted ? "accepted" : "REFUSED", a.cmd_id);
            break;
        }
        default:
            break;
    }
}

void Gateway::tick() {
    while (!radio.inbox.empty()) {
        auto d = radio.inbox.front();
        radio.inbox.pop_front();
        Frame f;
        if (!decodeFrame(d.data(), d.size(), key_, &f)) continue;
        uint32_t k = uint32_t(f.src) << 16 | f.seq;
        if (seen_.count(k)) continue;
        seen_.insert(k);
        if (f.dst == cfg::GATEWAY_ADDR || f.dst == cfg::BROADCAST_ADDR) onFrame(f);
    }
    // Weather beacon every 5 min doubles as the gateway heartbeat.
    if (!lastWeather_ || g_ms - lastWeather_ >= 300000) { lastWeather_ = g_ms; sendWeather(2.5f, 315); }
    pumpUploads();
    if (!txq_.empty() && int32_t(g_ms - radio.busyUntil) >= 0) {
        auto& d = txq_.front();
        uint32_t at = loraAirtimeMs(d.size());
        radio.busyUntil = g_ms + at + 20;
        g_medium.transmit(&radio, d.data(), d.size(), at);
        txq_.pop_front();
    }
}

}  // namespace sim
