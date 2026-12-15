#include "route.h"

namespace ms60 {

uint32_t crc32(const void* data, size_t len, uint32_t crc) {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    crc = ~crc;
    while (len--) {
        crc ^= *p++;
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return ~crc;
}

uint16_t crc16(const void* data, size_t len) {  // CRC-16/CCITT-FALSE
    const uint8_t* p = static_cast<const uint8_t*>(data);
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc ^= uint16_t(*p++) << 8;
        for (int k = 0; k < 8; k++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
}

uint32_t Route::computeCrc() const {
    uint32_t c = crc32(wp, sizeof(Waypoint) * hdr.count);
    c = crc32(park, sizeof(Waypoint) * hdr.park_count, c);
    uint8_t meta[6] = {uint8_t(hdr.version), uint8_t(hdr.version >> 8), uint8_t(hdr.sector),
                       uint8_t(hdr.sector >> 8), hdr.loop, hdr.park_count};
    return crc32(meta, sizeof meta, c);
}

bool RouteReceiver::begin(const RouteHeader& h) {
    if (h.count == 0 || h.count > cfg::MAX_WAYPOINTS || h.park_count > cfg::MAX_PARK_POINTS) return false;
    staging_.hdr = h;
    memset(staging_.wp, 0, sizeof staging_.wp);
    memset(staging_.park, 0, sizeof staging_.park);
    chunks_ = (h.count + cfg::WAYPOINTS_PER_CHUNK - 1) / cfg::WAYPOINTS_PER_CHUNK;
    have_ = 0;
    havePark_ = (h.park_count == 0);
    active_ = true;
    return true;
}

bool RouteReceiver::chunk(uint16_t version, uint16_t first, const Waypoint* w, uint8_t n, bool park) {
    if (!active_ || version != staging_.hdr.version) return false;
    if (park) {
        if (first != 0 || n != staging_.hdr.park_count) return false;
        memcpy(staging_.park, w, n * sizeof(Waypoint));
        havePark_ = true;
        return true;
    }
    if (first % cfg::WAYPOINTS_PER_CHUNK != 0 || first + n > staging_.hdr.count) return false;
    memcpy(&staging_.wp[first], w, n * sizeof(Waypoint));
    uint16_t idx = first / cfg::WAYPOINTS_PER_CHUNK;
    if (idx < 64) have_ |= (1ULL << idx);
    return true;
}

uint64_t RouteReceiver::missingMask() const {
    uint64_t all = chunks_ >= 64 ? ~0ULL : ((1ULL << chunks_) - 1);
    return all & ~have_;
}

bool RouteReceiver::complete() const { return active_ && havePark_ && missingMask() == 0; }

bool RouteReceiver::commit(Route* out) {
    bool ok = complete() && staging_.valid();
    if (ok) *out = staging_;
    active_ = false;
    return ok;
}

}  // namespace ms60
