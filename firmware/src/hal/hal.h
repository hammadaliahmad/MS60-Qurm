// Hardware abstraction. The core (src/core) only talks to the boat through
// this interface, so the same logic runs on the ESP32-S3 (src/platform/esp32)
// and in the desktop simulator (sim/). All units are SI unless named.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ms60 {

enum class Side : uint8_t { Port = 0, Stbd = 1 };
enum class SonarId : uint8_t { Forward = 0, Depth = 1 };
constexpr int NUM_ULTRASONICS = 6;
// Ultrasonic order: 0 fore (hood face), 1 stbd fwd (X520), 2 stbd mid (X300),
// 3 aft (stern crown, stbd), 4 port mid (X300), 5 port fwd (X520).
// ASSUMED placement split; the dossier names fore, sides at X300/X520 and aft.
enum class Ultra : uint8_t { Fore = 0, StbdFwd, StbdMid, Aft, PortMid, PortFwd };

struct ImuSample {
    bool  valid = false;
    float roll_deg = 0, pitch_deg = 0;   // + roll = stbd down, + pitch = bow up
    float yaw_rate_dps = 0;              // + = turning to starboard (clockwise)
    float mag_heading_deg = 0;           // tilt-compensated, true north, 0..360
    float accel_g = 1.0f;                // |a|, used to spot impacts
};

struct GnssFix {
    bool     valid = false;
    double   lat_deg = 0, lon_deg = 0;
    float    hdop = 99;
    uint8_t  sats = 0;
    float    sog_ms = 0;                 // speed over ground
    float    cog_deg = 0;                // course over ground
    uint32_t utc = 0;                    // unix seconds
};

struct Echo { float range_m; float strength; };
struct PingResult {
    bool    done = false;
    bool    timed_out = false;
    uint8_t n = 0;
    Echo    echoes[6];                   // nearest first
};

struct MotorTelemetry {
    float current_a = 0;
    float rpm = 0;                       // signed
    float esc_temp_c = 25;
    bool  stalled = false;
};

struct BatteryInfo {
    float soc = 1.0f;                    // 0..1, from BMS coulomb counter
    float voltage = 13.2f;
    float cell_temp_c = 25;
    float charge_w = 0;                  // solar power into battery now
    float load_w = 0;
};

struct BayEnv {
    bool  valid = false;
    float pressure_kpa = 101.3f;
    float humidity_pct = 20;
    float temp_c = 30;
};

struct OpticRaw {
    bool     valid = false;
    uint16_t ch415 = 0, ch445 = 0, ch680 = 0;
    uint16_t full_scale = 65535;
};

class Board {
public:
    virtual ~Board() = default;

    // time
    virtual uint32_t millis() = 0;

    // propulsion. watts > 0 forward, < 0 reverse. The board maps watts to the
    // ESC pulse width with its calibration table.
    virtual void setMotorPower(Side s, float watts) = 0;
    virtual void brake(Side s) = 0;                  // ESC active brake
    virtual MotorTelemetry motor(Side s) = 0;

    // navigation sensors
    virtual ImuSample imu() = 0;
    virtual GnssFix gnss() = 0;

    // sonars (455 kHz) and ultrasonics (40 kHz in air). Non-blocking:
    // start, then poll until done. Only one transducer is ever active (FW-9).
    virtual bool startSonar(SonarId id) = 0;
    virtual PingResult pollSonar(SonarId id) = 0;
    virtual bool startUltrasonic(uint8_t idx) = 0;
    virtual PingResult pollUltrasonic(uint8_t idx) = 0;

    // oil optics
    virtual void setUvLed(bool on) = 0;
    virtual OpticRaw readOptics() = 0;

    // power and bay
    virtual BatteryInfo battery() = 0;
    virtual void setChargeLimit(float fraction) = 0;  // 0 = stop charging, 1 = full
    virtual void setPropulsionRail(bool on) = 0;      // fused propulsion branch
    virtual void setSensorRail(bool on) = 0;          // sonar AFEs, ultrasonics, optics
    virtual BayEnv bay() = 0;
    virtual bool leakDetected() = 0;
    virtual void armBeacon() = 0;

    // radio (SX1262). send() is async; returns false when the radio is busy.
    virtual bool radioSend(const uint8_t* data, size_t len) = 0;
    virtual int  radioReceive(uint8_t* buf, size_t max, int16_t* rssi) = 0;
    virtual uint32_t radioAirtimeMs(size_t len) = 0;

    // persistent storage (NVS on the ESP32). Blobs keyed by short names.
    virtual bool storeSave(const char* key, const void* data, size_t len) = 0;
    virtual size_t storeLoad(const char* key, void* data, size_t max) = 0;

    // identity, crypto key and logging
    virtual uint16_t nodeId() = 0;
    virtual void networkKey(uint8_t key[16]) = 0;
    virtual void log(const char* fmt, ...) = 0;
};

}  // namespace ms60
