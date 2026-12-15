// Patrol route: a closed or open loop of waypoints set by the control centre,
// plus the sector's park (sentry / choke) points. Routes are versioned and
// stored double-buffered in flash, so an upload that is cut off never
// replaces the route the boat is using.
#pragma once
#include <stdint.h>
#include <string.h>
#include "config.h"

namespace ms60 {

enum WaypointFlags : uint8_t {
    WP_SENSITIVE = 1 << 0,  // FW-20 sensitive zone: max 0.15 m/s, 1 W per side
    WP_SENSE     = 1 << 1,  // stop here and take a held optical reading
    WP_SHELTER   = 1 << 2,  // FW-13 sheltered spot usable for wind parking
    WP_NO_REVERSE= 1 << 3,  // ASSUMED: leg where reversing is unsafe (narrow)
};

#pragma pack(push, 1)
struct Waypoint {             // 12 bytes on the wire and in flash
    int32_t  lat_e7;          // degrees x 1e7
    int32_t  lon_e7;
    uint8_t  speed_cms;       // leg speed cap in cm/s (0 = default cruise)
    uint8_t  flags;
    uint16_t loiter_s;        // hold time on arrival
};

struct RouteHeader {
    uint16_t version = 0;     // set by control centre, increases on every change
    uint16_t sector = 0;
    uint16_t count = 0;
    uint8_t  loop = 1;        // 1 = closed loop, 0 = out and back
    uint8_t  park_count = 0;
    uint32_t crc = 0;         // CRC-32 over the waypoints and park points
};
#pragma pack(pop)

struct Route {
    RouteHeader hdr;
    Waypoint wp[cfg::MAX_WAYPOINTS];
    Waypoint park[cfg::MAX_PARK_POINTS];

    uint32_t computeCrc() const;
    bool valid() const { return hdr.count > 0 && hdr.count <= cfg::MAX_WAYPOINTS && computeCrc() == hdr.crc; }
    void seal() { hdr.crc = computeCrc(); }
};

uint32_t crc32(const void* data, size_t len, uint32_t crc = 0);
uint16_t crc16(const void* data, size_t len);

// Receives a route in chunks (selective repeat: the boat reports which chunks
// it still misses). Only a complete, CRC-checked route can be committed.
class RouteReceiver {
public:
    // Returns false if the upload is refused (too big).
    bool begin(const RouteHeader& h);
    bool chunk(uint16_t version, uint16_t first, const Waypoint* w, uint8_t n, bool park);
    bool complete() const;
    uint16_t version() const { return staging_.hdr.version; }
    bool active() const { return active_; }
    // Bitmap of chunks still missing (bit i = chunk i), first 64 chunks.
    uint64_t missingMask() const;
    // Validates the CRC and copies into out. Ends the upload either way.
    bool commit(Route* out);
    void abort() { active_ = false; }

private:
    Route staging_;
    uint64_t have_ = 0;
    bool havePark_ = false;
    uint16_t chunks_ = 0;
    bool active_ = false;
};

}  // namespace ms60
