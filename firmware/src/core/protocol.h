// Over-the-air message formats between the boats, the gateway buoy and the
// control centre. All multi-byte fields are little-endian (native on both the
// ESP32-S3 and x86), structs are packed. See docs/PROTOCOL.md.
//
// Frame on air:
//   [0]    0xA0 | protocol version
//   [1]    network id
//   [2..3] origin node      [4..5] destination node (0 = gateway, FFFF = all)
//   [6..7] origin sequence  [8]    ttl (high nibble) | hops (low nibble)
//   [9]    message type
//   [10..n-5] AES-128-CTR encrypted payload
//   [n-4..n-1] AES-CMAC tag, truncated to 4 bytes, over bytes 0..n-5 with
//              byte 8 zeroed (relays change it)
#pragma once
#include <stdint.h>
#include "geo.h"
#include "route.h"

namespace ms60 {

constexpr size_t FRAME_HDR = 10;
constexpr size_t FRAME_MIC = 4;
constexpr size_t MAX_PAYLOAD = cfg::MAX_FRAME - FRAME_HDR - FRAME_MIC;

enum class MsgType : uint8_t {
    Status       = 0x01,  // boat -> gw, heartbeat every 5 min (FW-22)
    Alert        = 0x02,  // boat -> gw, oil alert (FW-4, FW-23)
    AlertAck     = 0x03,  // gw -> boat
    Sos          = 0x04,  // boat -> all, flooding (FW-25)
    Event        = 0x05,  // boat -> gw, capsize / clog / stuck / service flags
    RouteBegin   = 0x10,  // gw -> boat
    RouteChunk   = 0x11,  // gw -> boat
    RouteCommit  = 0x12,  // gw -> boat
    RouteStatus  = 0x13,  // boat -> gw
    Command      = 0x20,  // gw -> boat
    CommandAck   = 0x21,  // boat -> gw
    Tide         = 0x30,  // gw -> all, tide table for the reserve
    Weather      = 0x31,  // gw -> all, wind from the gateway's station
    Confirm      = 0x40,  // boat -> gw/all, second-boat confirmation (FW-23)
};

enum class OilStatus : uint8_t { Clean = 0, Suspected = 1, High = 2, AlgaeBloom = 3 };

enum class BoatMode : uint8_t {
    Boot = 0, Parked, Patrol, Verify, Avoid, Returning, Hold, LowPower,
    Capsized, LeakSos, Stuck, Rendezvous, GoTo,
};

enum FaultFlags : uint16_t {
    F_GNSS_POOR     = 1 << 0,
    F_GNSS_LOST     = 1 << 1,
    F_FLS_INVALID   = 1 << 2,
    F_DEPTH_INVALID = 1 << 3,
    F_CLOG_PORT     = 1 << 4,
    F_CLOG_STBD     = 1 << 5,
    F_ESC_HOT       = 1 << 6,
    F_LEAK          = 1 << 7,
    F_VENT_BLOCKED  = 1 << 8,
    F_DESICCANT     = 1 << 9,
    F_WINDOW_DIRTY  = 1 << 10,
    F_GATEWAY_LOST  = 1 << 11,
    F_LOW_BATTERY   = 1 << 12,
    F_CHARGE_TEMP   = 1 << 13,
    F_ULTRA_INVALID = 1 << 14,
    F_STUCK         = 1 << 15,
};

enum class Cmd : uint8_t {
    Hold = 1,           // stop and hold position (drift) until Resume
    Resume = 2,         // continue patrol
    ReturnToPark = 3,   // go to park point `param` (index)
    GoToVerify = 4,     // go to lat/lon and take a held optical reading
    PatrolNow = 5,      // start a patrol leg now (if energy allows)
    RequestStatus = 6,
    ClearFaults = 7,
    PurgeThrusters = 8,
    SetPatrolBudget = 9,// param = minutes per day override (0 = automatic)
    Reboot = 10,
    Via = 11,           // water via-point for the next GoTo / return: param = index (0 clears the list)
};

enum class EventCode : uint8_t {
    Capsized = 1, Righted = 2, ClogPurge = 3, ClogFailed = 4, Stuck = 5,
    Overheat = 6, ServiceVent = 7, ServiceDesiccant = 8, WindowDirty = 9,
    HazardStop = 10, GnssLost = 11, RouteActivated = 12, LowBattery = 13,
};

#pragma pack(push, 1)
struct MsgStatus {
    uint32_t utc;
    int32_t  lat_e7, lon_e7;
    uint16_t heading_d10;     // degrees x 10
    uint8_t  speed_cms;
    uint8_t  mode;            // BoatMode
    uint16_t faults;          // FaultFlags
    uint8_t  soc_pct;
    uint8_t  depth_cm;        // 255 = unknown
    uint16_t route_version;
    uint16_t wp_index;
    uint8_t  pending_alerts;
    uint8_t  bay_rh_pct;
    uint8_t  hdop_d10;
    uint8_t  patrol_min_left;
};

struct MsgAlert {
    uint16_t alert_id;
    uint32_t utc;
    int32_t  lat_e7, lon_e7;
    uint8_t  hdop_d10;
    uint16_t blue_445;
    uint16_t red_680;
    uint16_t ratio_e3;        // oil/algae ratio x 1000
    uint8_t  status;          // OilStatus
    uint8_t  confidence_pct;
    uint8_t  depth_cm;
    uint8_t  battery_pct;
    uint16_t drift_dir_deg;   // 0xFFFF = not yet known (FW-24)
    uint8_t  drift_cms;
    uint8_t  edge_radius_m;   // slick edge mapped during verify, 0 = unknown
    uint8_t  detections;      // how many hits this alert summarises
    uint8_t  tide_phase;      // 0 unknown, 1 flood, 2 ebb, 3 slack (FW-24)
    uint8_t  confirmed_by;    // number of other boats that confirmed (FW-23)
};

struct MsgAlertAck { uint16_t alert_id; };

struct MsgSos {
    uint32_t utc;
    int32_t  lat_e7, lon_e7;
    uint8_t  reason;          // 1 = leak, 2 = humidity jump
    uint8_t  repeat;          // 1..3
};

struct MsgEvent {
    uint32_t utc;
    int32_t  lat_e7, lon_e7;
    uint8_t  code;            // EventCode
    uint16_t detail;
};

struct MsgRouteBegin { RouteHeader hdr; };
struct MsgRouteChunkHdr { uint16_t version; uint16_t first; uint8_t park; uint8_t n; };
struct MsgRouteCommit { uint16_t version; uint8_t activate_now; };
struct MsgRouteStatus {
    uint16_t version;
    uint8_t  state;           // 0 receiving, 1 complete, 2 active, 3 rejected
    uint64_t missing;
};

struct MsgCommand {
    uint8_t  cmd;             // Cmd
    uint16_t cmd_id;
    int32_t  lat_e7, lon_e7;
    uint16_t param;
};
struct MsgCommandAck { uint16_t cmd_id; uint8_t accepted; };

struct TideEvent { uint32_t utc; int16_t height_cm; uint8_t high; };
struct MsgTide { uint8_t n; TideEvent ev[8]; };
struct MsgWeather { uint8_t wind_dms; uint16_t wind_from_deg; };

struct MsgConfirm {
    uint16_t orig_node;
    uint16_t orig_alert;
    uint8_t  status;          // OilStatus seen by the confirming boat
    int32_t  lat_e7, lon_e7;
};
#pragma pack(pop)

static_assert(sizeof(MsgStatus) <= MAX_PAYLOAD, "status too big");
static_assert(sizeof(MsgAlert) <= MAX_PAYLOAD, "alert too big");
static_assert(sizeof(MsgTide) <= MAX_PAYLOAD, "tide too big");
static_assert(sizeof(MsgRouteChunkHdr) + cfg::WAYPOINTS_PER_CHUNK * sizeof(Waypoint) <= MAX_PAYLOAD,
              "route chunk too big");

struct Frame {
    uint8_t  net = 0;
    uint16_t src = 0, dst = 0, seq = 0;
    uint8_t  ttl = 0, hops = 0;
    MsgType  type = MsgType::Status;
    uint8_t  payload[MAX_PAYLOAD];
    uint8_t  len = 0;
};

// Encrypts and authenticates. Returns the frame length, 0 on error.
size_t encodeFrame(const Frame& f, const uint8_t key[16], uint8_t* out, size_t max);
// Verifies, decrypts. Returns false on a bad tag, version or length.
bool decodeFrame(const uint8_t* in, size_t len, const uint8_t key[16], Frame* f);
// Rewrites ttl/hops in an encoded frame for relaying (no re-encryption).
void setFrameTtl(uint8_t* frame, uint8_t ttl, uint8_t hops);


}  // namespace ms60
