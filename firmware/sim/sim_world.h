// Desktop simulator: a simple creek world, boat physics, a shared LoRa
// channel and a SimBoard that implements the firmware's Board interface.
#pragma once
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "../src/core/geo.h"
#include "../src/core/route.h"
#include "../src/hal/hal.h"

namespace sim {
using namespace ms60;

extern uint32_t g_ms;          // simulated time
extern uint32_t g_utc0;        // UTC at g_ms = 0
extern LocalFrame g_frame;     // world <-> lat/lon

struct Circle { Vec2 c; float r; };

struct World {
    float baseDepth = 0.60f;
    std::vector<Circle> shallows;     // mud banks: 8 cm plateau, sloping edges
    std::vector<Circle> roots;        // submerged: forward sonar sees them
    std::vector<Circle> branches;     // above water: ultrasonics see them
    Circle slick{{0, 0}, 0};
    uint32_t slickFromMs = 0;
    Circle algae{{0, 0}, 0};
    Vec2 current{0.02f, 0.0f};        // weak tidal current, m/s
    float depthAt(Vec2 p) const;
};
extern World g_world;

// ---------------------------------------------------------------- radio
struct RadioNode;
struct Medium {
    std::vector<RadioNode*> nodes;
    float rangeM = 250;
    struct InFlight { RadioNode* from; std::vector<uint8_t> data; uint32_t arriveMs; };
    std::deque<InFlight> air;
    void transmit(RadioNode* from, const uint8_t* d, size_t n, uint32_t airtime);
    void deliver();
    uint64_t frames = 0;
};
extern Medium g_medium;
uint32_t loraAirtimeMs(size_t len);

struct RadioNode {
    std::function<Vec2()> pos;
    std::deque<std::vector<uint8_t>> inbox;
    uint32_t busyUntil = 0;
};

// ---------------------------------------------------------------- boat
struct SimBoat {
    // truth
    Vec2 p;
    float hdg = 0, v = 0, r = 0;    // r in deg/s
    float roll = 0;
    float soc = 0.85f;
    float wPort = 0, wStbd = 0;
    bool brakeP = false, brakeS = false;
    float clogPort = 1.0f;          // current multiplier (1 = clean)
    uint32_t gnssOutFrom = 0, gnssOutTo = 0;
    uint32_t invertFrom = 0, invertTo = 0;  // forced capsize window
    uint32_t leakAt = 0;
    int collisions = 0;
    uint32_t lastCollisionMs = 0;
    float distance = 0;
    void step(float dt);
};

class SimBoard : public Board {
public:
    SimBoard(uint16_t id, SimBoat* boat);
    uint16_t id;
    SimBoat* boat;
    RadioNode radio;
    std::map<std::string, std::vector<uint8_t>> store;
    bool quiet = false;

    uint32_t millis() override { return g_ms; }
    void setMotorPower(Side s, float watts) override;
    void brake(Side s) override;
    MotorTelemetry motor(Side s) override;
    ImuSample imu() override;
    GnssFix gnss() override;
    bool startSonar(SonarId id) override;
    PingResult pollSonar(SonarId id) override;
    bool startUltrasonic(uint8_t idx) override;
    PingResult pollUltrasonic(uint8_t idx) override;
    void setUvLed(bool on) override { uv_ = on; }
    OpticRaw readOptics() override;
    BatteryInfo battery() override;
    void setChargeLimit(float) override {}
    void setPropulsionRail(bool) override {}
    void setSensorRail(bool) override {}
    BayEnv bay() override;
    bool leakDetected() override { return boat->leakAt && g_ms >= boat->leakAt; }
    void armBeacon() override { log("BEACON ARMED: position every 10 min on its own cell"); }
    bool radioSend(const uint8_t* data, size_t len) override;
    int radioReceive(uint8_t* buf, size_t max, int16_t* rssi) override;
    uint32_t radioAirtimeMs(size_t len) override { return loraAirtimeMs(len); }
    bool storeSave(const char* key, const void* data, size_t len) override;
    size_t storeLoad(const char* key, void* data, size_t max) override;
    uint16_t nodeId() override { return id; }
    void networkKey(uint8_t key[16]) override;
    void log(const char* fmt, ...) override;

private:
    int activeSonar_ = -1, activeUltra_ = -1;
    uint32_t pingStart_ = 0;
    bool uv_ = false;
    GnssFix lastFix_;
    uint32_t lastFixMs_ = 0;
    uint32_t rng_;
    float noise(float sigma);
};

}  // namespace sim
