// Simulated gateway buoy + control centre. It speaks the same protocol as
// the boats (src/core/protocol.h): uploads routes, pushes the tide table and
// weather, acknowledges alerts and asks a neighbouring boat to confirm a
// single-boat oil suspicion (FW-23).
#pragma once
#include <map>
#include <set>
#include <vector>

#include "../src/core/protocol.h"
#include "sim_world.h"

namespace sim {

class Gateway {
public:
    Gateway();
    RadioNode radio;
    Vec2 pos{0, 0};

    void uploadRoute(uint16_t boat, const Route& r, bool activateNow);
    void sendTide(const MsgTide& t);
    void sendWeather(float windMs, float fromDeg);
    void command(uint16_t boat, Cmd c, uint16_t cmdId = 0, Vec2 at = {}, uint16_t param = 0);
    void tick();

    std::map<uint16_t, MsgStatus> lastStatus;
    std::map<uint16_t, Vec2> boatPos;
    int alertsReceived = 0, sosReceived = 0, eventsReceived = 0, confirmations = 0;
    std::vector<std::string> log;

private:
    void send(uint16_t dst, MsgType t, const void* p, uint8_t len);
    void onFrame(const Frame& f);
    void pumpUploads();
    void say(const char* fmt, ...);

    uint16_t seq_ = 1;
    uint8_t key_[16];
    std::set<uint32_t> seen_;
    std::deque<std::vector<uint8_t>> txq_;
    uint32_t lastWeather_ = 0;
    struct Upload { Route r; bool now; uint32_t lastMs; int stage; uint64_t missing; int tries; };
    std::map<uint16_t, Upload> uploads_;
    std::set<uint32_t> verifyRequested_;
    std::vector<Vec2> incidents_;
};

}  // namespace sim
