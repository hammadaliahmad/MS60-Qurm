// MS-60 Qurm firmware: compile-time configuration.
//
// Every number here comes from the Rev D specification dossier (14 Dec 2026)
// unless it is marked ASSUMED. Values marked (tune) are the dossier's own
// starting values, to be set from prototype tests.
#pragma once
#include <stdint.h>

namespace ms60 {
namespace cfg {

// ---------------------------------------------------------------- identity
constexpr uint8_t  PROTOCOL_VERSION = 1;
constexpr uint16_t GATEWAY_ADDR     = 0x0000;   // control centre / gateway buoy
constexpr uint16_t BROADCAST_ADDR   = 0xFFFF;

// ---------------------------------------------------------------- loop timing
constexpr uint32_t CONTROL_PERIOD_MS = 20;      // 50 Hz control loop
constexpr uint32_t NAV_PERIOD_MS     = 100;     // 10 Hz guidance
constexpr uint32_t SLOW_PERIOD_MS    = 1000;    // 1 Hz housekeeping

// ---------------------------------------------------------------- propulsion
constexpr float CRUISE_SPEED_MS        = 0.40f; // mission profile
constexpr float SLOW_SPEED_MS          = 0.15f; // FW-11, FW-20, sonar-invalid
constexpr float SHALLOW_SPEED_MS       = 0.30f; // FW-6, 12 to 15 cm
constexpr float MAX_THRUST_W_PER_SIDE  = 4.0f;  // budget 2 x 4 W
constexpr float REVERSE_BRAKE_W        = 3.0f;  // FW-10: 3 W per side reverse
constexpr float SENSITIVE_MAX_W        = 1.0f;  // FW-20
constexpr uint32_t SOFT_START_MS       = 5000;  // FW-15 restart ramp, wildlife soft start
constexpr float POWER_SLEW_W_PER_S     = 2.0f;  // general soft-start slew
// Motor power -> speed model used to pick a feed-forward command.
// 2.3 W total (1.15 W per side) at 0.40 m/s, drag ~ v^3.
constexpr float W_PER_SIDE_AT_CRUISE   = 1.15f;

// FW-14 clog purge
constexpr float    CLOG_CURRENT_EXCESS   = 0.25f;  // 25 % over RPM table
constexpr uint32_t CLOG_DETECT_MS        = 10000;
constexpr uint32_t CLOG_PURGE_MS         = 3000;
constexpr uint8_t  CLOG_MAX_PURGES       = 3;

// FW-16 ESC heat
constexpr float ESC_DERATE_C = 60.0f;
constexpr float ESC_STOP_C   = 75.0f;
constexpr uint32_t STALL_STOP_MS = 2000;

// ---------------------------------------------------------------- collision
constexpr float    FLS_MIN_RANGE_M      = 0.15f;  // FW-6 blind zone
constexpr float    FLS_MAX_RANGE_M      = 4.0f;   // FW-6 gate
constexpr uint8_t  FLS_CONFIRM_PINGS    = 2;      // FW-6
constexpr float    REVERSE_DIST_M       = 0.5f;   // FW-6, FW-7
constexpr float    STOP_DEPTH_M         = 0.12f;  // FW-6
constexpr float    SHALLOW_DEPTH_M      = 0.15f;  // FW-6
constexpr float    SENSITIVE_DEPTH_M    = 0.30f;  // FW-20
constexpr float    BED_MASK_MARGIN_M    = 0.10f;  // echo this near the bed counts as bed (tune)
constexpr float    BOAT_DRAFT_M         = 0.092f; // Rev D waterline
constexpr float    FLS_DEPTH_BELOW_WL_M = 0.031f; // forward sonar 31 mm under WL
constexpr float    FLS_TILT_DEG         = 3.0f;
constexpr float    FLS_BEAM_V_DEG       = 7.8f;
constexpr float    DEPTH_SONAR_TILT_DEG = 45.0f;
constexpr float    SOUND_SPEED_WATER    = 1540.0f;  // 35 C, 45 PSU (approx.)
constexpr float    ULTRA_STOP_M         = 0.60f;    // = FW-6 stop distance at 0.40 m/s (0.58 m)
constexpr float    ULTRA_MIN_M          = 0.25f;    // JSN-SR04T minimum
constexpr float    ULTRA_MAX_M          = 4.5f;

// FW-9 ping scheduler
constexpr uint32_t PING_TIMEOUT_MS      = 40;
constexpr uint32_t FLS_PERIOD_MS        = 66;     // 15 Hz

// FW-8 obstacle memory
constexpr float    GRID_CELL_M          = 0.10f;
constexpr int      GRID_CELLS           = 96;     // 9.6 m square, boat-centred, scrolls
constexpr uint32_t GRID_FADE_MS         = 600000; // 10 min
constexpr float    SIDE_CLEAR_BASE_M    = 0.30f;
constexpr float    SIDE_CLEAR_TIME_S    = 1.5f;

// ---------------------------------------------------------------- navigation
constexpr float    CORRIDOR_M           = 3.0f;   // FW-11
constexpr float    HDOP_SLOW            = 2.5f;
constexpr uint8_t  MIN_SATS             = 6;
constexpr float    HDOP_HOLD            = 5.0f;
constexpr uint32_t DEAD_RECKON_MAX_MS   = 30000;  // fault table
constexpr float    MAX_TURN_RATE_DPS    = 30.0f;  // FW-12
constexpr float    GNSS_COURSE_MIN_MS   = 0.15f;  // FW-12
constexpr float    WAYPOINT_RADIUS_M    = 1.5f;   // ASSUMED
constexpr float    LOOKAHEAD_M          = 2.0f;   // ASSUMED line-of-sight guidance
constexpr float    HEADING_KP = 2.0f, HEADING_KI = 0.05f, HEADING_KD = 0.4f; // (tune)
constexpr float    RATE_KP    = 0.04f;            // W per deg/s error (tune)

// Stuck detection (fault table)
constexpr uint32_t STUCK_DETECT_MS      = 20000;  // ASSUMED
constexpr float    STUCK_MIN_PROGRESS_M = 0.5f;   // ASSUMED
constexpr uint8_t  STUCK_MAX_TRIES      = 3;

// FW-13 wind
constexpr float    WIND_PARK_MS         = 6.0f;

// ---------------------------------------------------------------- capsize FW-15
constexpr float    INVERTED_ROLL_DEG    = 120.0f; // ASSUMED: |roll| past this = inverted
constexpr uint32_t INVERTED_MOTOR_OFF_MS= 2000;
constexpr uint32_t INVERTED_KICK_MS     = 20000;
constexpr uint32_t KICK_PULSE_MS        = 500;
constexpr uint32_t UPRIGHT_RESTART_MS   = 10000;

// ---------------------------------------------------------------- oil optics FW-1..5
constexpr uint32_t UV_PERIOD_MS         = 100;    // 10 Hz
constexpr uint32_t UV_PULSE_MS          = 10;
constexpr uint32_t UV_DARK_LEAD_MS      = 5;
constexpr float    GLINT_FRACTION       = 0.80f;
constexpr float    OPTIC_MAX_TILT_DEG   = 5.0f;
constexpr float    HOOD_MIN_M           = 0.12f;
constexpr float    HOOD_MAX_M           = 0.20f;
constexpr float    HOOD_REF_M           = 0.16f;  // normalisation reference
constexpr float    OIL_BLUE_THRESH      = 2.5f;   // x clean-water baseline (tune)
constexpr float    ALGAE_RATIO_MAX      = 0.6f;   // red/blue under this = not algae (tune)
constexpr float    ALGAE_RED_THRESH     = 2.5f;   // x baseline (tune)
constexpr uint8_t  HIGH_CONF_HITS       = 3;
constexpr uint32_t VERIFY_HOLD_MIN_MS   = 30000;
constexpr uint32_t VERIFY_HOLD_MAX_MS   = 60000;
constexpr float    WINDOW_DRIFT_FRAC    = 0.25f;  // FW-3
constexpr uint32_t WINDOW_DRIFT_MS      = 24UL * 3600 * 1000;

// ---------------------------------------------------------------- energy FW-17/18
constexpr float BATTERY_WH          = 154.0f;
constexpr float SOC_SENSE_ONLY      = 0.40f;
constexpr float SOC_LOW_POWER       = 0.25f;
constexpr float SOC_PROPULSION_FLOOR= 0.20f;
constexpr float CHARGE_MIN_C        = 0.0f;
constexpr float CHARGE_DERATE_C     = 45.0f;
constexpr float CHARGE_STOP_C       = 55.0f;
constexpr float PATROL_W            = 2.3f + 0.25f + 0.90f; // thrusters + FLS + electronics
constexpr float IDLE_W              = 0.90f;
constexpr float LOW_POWER_W         = 0.45f;
constexpr float NOMINAL_PATROL_MIN  = 120.0f; // ~2 h a day

// ---------------------------------------------------------------- bay FW-25/26/27
constexpr float    HUMIDITY_SERVICE_PCT = 30.0f;
constexpr uint32_t HUMIDITY_SERVICE_MS  = 24UL * 3600 * 1000;
constexpr float    HUMIDITY_JUMP_PCT    = 15.0f;  // ASSUMED: jump within 10 min = leak sign
constexpr float    VENT_DEV_KPA         = 3.0f;
constexpr uint32_t VENT_DEV_MS          = 3600UL * 1000;
constexpr uint8_t  SOS_REPEATS          = 3;

// ---------------------------------------------------------------- radio FW-21/22
constexpr float    RF_FREQ_MHZ          = 868.1f;
constexpr float    RF_ERP_LIMIT_DBM     = 14.0f;  // ASSUMED 25 mW ERP: confirm with TDRA
constexpr float    ANTENNA_GAIN_DBI     = 5.0f;   // worst case of the 3-5 dBi whip
constexpr float    CABLE_LOSS_DB        = 0.5f;
// ERP = conducted + gain(dBi) - 2.15 - cable loss.
constexpr float    RF_TX_DBM = RF_ERP_LIMIT_DBM - (ANTENNA_GAIN_DBI - 2.15f) + CABLE_LOSS_DB;
constexpr float    DUTY_CYCLE           = 0.01f;  // 1 % per rolling hour (ASSUMED band g1)
constexpr uint32_t DUTY_WINDOW_MS       = 3600UL * 1000;
constexpr uint8_t  LORA_SF              = 9;
constexpr float    LORA_BW_KHZ          = 125.0f;
constexpr uint8_t  LORA_CR              = 5;      // 4/5
constexpr uint8_t  MAX_FRAME            = 115;    // SF9/BW125 EU868 max payload
constexpr uint32_t HEARTBEAT_MS         = 5UL * 60 * 1000;
constexpr uint32_t GATEWAY_LOST_MS      = 30UL * 60 * 1000;
constexpr uint32_t GATEWAY_RENDEZVOUS_MS= 6UL * 3600 * 1000;
constexpr uint8_t  MESH_TTL             = 4;
constexpr uint8_t  ALERT_QUEUE_LEN      = 32;
constexpr uint8_t  WAYPOINTS_PER_CHUNK  = 6;

// FW-22 retry ladder (minutes), then every 15 min.
constexpr uint16_t RETRY_MIN[] = {1, 2, 5, 10};
constexpr uint16_t RETRY_STEADY_MIN = 15;

// FW-24 drift
constexpr uint8_t  DRIFT_MIN_DETECTIONS = 3;
constexpr uint32_t DRIFT_MIN_SPAN_MS    = 30UL * 60 * 1000;

// ---------------------------------------------------------------- route
constexpr uint16_t MAX_WAYPOINTS = 256;
constexpr uint8_t  MAX_PARK_POINTS = 4;

}  // namespace cfg
}  // namespace ms60
