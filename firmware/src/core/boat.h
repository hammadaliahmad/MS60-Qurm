// Top level: owns every subsystem and runs the mission state machine.
// Call Boat::loop() continuously from the main loop / a FreeRTOS task.
#pragma once
#include <stdint.h>
#include "../hal/hal.h"
#include "alerts.h"
#include "config.h"
#include "energy.h"
#include "mesh.h"
#include "nav.h"
#include "oil.h"
#include "propulsion.h"
#include "route.h"
#include "safety.h"
#include "sensing.h"

namespace ms60 {

class Boat : public MeshListener {
public:
    void begin(Board* b, uint8_t netId);
    void loop();

    // MeshListener
    void onFrame(const Frame& f, int16_t rssi) override;

    // Introspection (simulator, tests, debug console)
    BoatMode mode() const { return mode_; }
    Vec2 position() const { return nav_.position(); }
    float heading() const { return headingEst_.heading(); }
    float speed() const { return speedModel_.speed(); }
    uint16_t faults() const { return faults_; }
    const Route& route() const { return routes_[active_]; }
    uint16_t waypointIndex() const { return nav_.index(); }
    const SonarState& sonar() const { return pings_.state(); }
    const AlertStore& alerts() const { return alerts_; }
    const EnergyManager& energy() const { return energy_; }
    const LocalFrame& frame() const { return frame_; }
    uint32_t hazardStops() const { return hazardStops_; }
    static const char* modeName(BoatMode m);

private:
    // --- loop stages
    void controlStep(uint32_t now, float dt);
    void slowStep(uint32_t now);
    void setMode(BoatMode m, const char* why);

    // --- mode handlers: return desired heading/speed through out params
    void runPatrol(uint32_t now, float* hdg, float* spd);
    void runVerify(uint32_t now, float* hdg, float* spd);
    void runAvoid(uint32_t now, float dt);
    void runStuck(uint32_t now, float dt);
    bool runGoTo(Vec2 target, float speed, float radius, float* hdg, float* spd);
    bool runVias(float* hdg, float* spd);        // control-centre via points, in order
    bool runBacktrack(float* hdg, float* spd);   // the same via points in reverse, after a GoTo
    bool runReturn(int park, float* hdg, float* spd);
    void startAvoid(uint32_t now, const char* why);
    void startVerify(uint32_t now, BoatMode resumeTo);
    bool safetyCaps(uint32_t now, float hdgWant, float* spd);
    void drive(float hdgWant, float spdWant, float dt, uint32_t now);
    int nearestPark(uint8_t needFlags) const;

    // --- comms
    void sendStatus();
    void sendEvent(EventCode c, uint16_t detail = 0);
    void raiseAlert(const OilReading& r, OilStatus st, uint8_t conf);
    void handleCommand(const MsgCommand& c);
    void handleRouteBegin(const MsgRouteBegin& m);
    void handleRouteChunk(const uint8_t* p, uint8_t len);
    void handleRouteCommit(const MsgRouteCommit& m);
    void sendRouteStatus(uint8_t state);
    void activatePending();
    void loadRoutes();
    void saveRoute(uint8_t slot);
    void fillPos(int32_t* lat, int32_t* lon) const;
    uint32_t utcNow() const;

    Board* b_ = nullptr;
    Mesh mesh_;
    PingScheduler pings_;
    ObstacleGrid grid_;
    HeadingEstimator headingEst_;
    HeadingController headingCtl_;
    SpeedModel speedModel_;
    Navigator nav_;
    Propulsion prop_;
    OilSensor oil_;
    OilAlertLogic oilLogic_;
    DriftEstimator drift_;
    EnergyManager energy_;
    TideTable tide_;
    CapsizeMonitor capsize_;
    BayMonitor bay_;
    AlertStore alerts_;
    RouteReceiver rx_;
    LocalFrame frame_;

    Route routes_[2];          // double buffer: active_ and the other one
    uint8_t active_ = 0;
    bool pendingRoute_ = false; // committed, waiting for the next waypoint

    BoatMode mode_ = BoatMode::Boot;
    BoatMode resumeMode_ = BoatMode::Patrol;
    uint16_t faults_ = 0;
    ImuSample imu_;
    float pitchLP_ = 0;
    float steerHdg_ = 0;            // obstacle-memory detour heading
    uint32_t steerMs_ = 0;
    GnssFix fix_;
    uint32_t lastCtrl_ = 0, lastNav_ = 0, lastSlow_ = 0, lastStatus_ = 0;
    uint32_t utcBase_ = 0, utcBaseMs_ = 0;
    bool held_ = false;              // control centre HOLD
    bool forcePatrol_ = false;
    float windMs_ = 0, windFromDeg_ = 0;
    uint32_t windCalmSince_ = 0;
    bool windParked_ = false;       // parked for wind until 30 min of calm
    float lastOilConfidence_ = 0;
    OilReading lastReading_;
    uint16_t lastAlertId_ = 0;

    // patrol bookkeeping
    uint32_t patrolStartMs_ = 0, loiterUntil_ = 0;
    float patrolMinutesUsed_ = 0;

    // avoid manoeuvre
    enum class AvoidPh : uint8_t { Brake, Reverse, Ping, Detour } avoidPh_ = AvoidPh::Brake;
    uint32_t avoidStart_ = 0;
    float avoidDist_ = 0, detourHdg_ = 0, detourLeft_ = 0;
    BoatMode avoidResume_ = BoatMode::Patrol;
    Vec2 hazardPos_;
    float hazardSpeed_ = 0, hazardDepth_ = 0, hazardTravel_ = 0;
    uint32_t hazardStops_ = 0;
    uint8_t avoidRepeats_ = 0;
    uint32_t lastAvoidMs_ = 0;
    float stopTable_[4] = {0, 0, 0, 0};  // max measured stop distance per depth band (FW-10)

    // stuck detection
    Vec2 progressRef_;
    uint32_t progressMs_ = 0;
    uint8_t stuckTries_ = 0;
    uint32_t stuckPhaseStart_ = 0;

    // verify
    enum class VerPh : uint8_t { Hold, LegOut, LegBack, Done } verPh_ = VerPh::Hold;
    uint32_t verStart_ = 0;
    Vec2 verCentre_;
    uint8_t verLeg_ = 0;
    float verEdge_[4] = {0, 0, 0, 0};
    uint8_t verHits_ = 0;
    OilStatus verBest_ = OilStatus::Clean;
    bool goToVerify_ = false;
    Vec2 goToTarget_;
    uint16_t confirmNode_ = 0, confirmAlert_ = 0;

    // Water-only transits. The boat has no map, so it never crosses open
    // ground on purpose: a GoTo follows the via points the control centre
    // planned over water (Cmd::Via), then retraces them; a return to the park
    // point walks back along the active route (known water) to the waypoint
    // nearest the park point before the last straight leg.
    static constexpr uint8_t MAX_VIA = 16;
    Vec2 via_[MAX_VIA];
    uint8_t viaN_ = 0, viaI_ = 0;
    int8_t backI_ = -1;
    int16_t retWp_ = -1, retGoal_ = -1;
    int8_t retStep_ = 1;
    bool retPlanned_ = false;

    // flooding
    uint8_t sosSent_ = 0;
    uint32_t lastSosMs_ = 0;

    // capsize
    bool wasCapsized_ = false;
    bool verBraked_ = false;        // verify hold: initial stop done
    bool limpHomePending_ = false;  // clog failed outside PATROL: go home when back on patrol

    // one-shot service flags already reported
    uint16_t reported_ = 0;
};

}  // namespace ms60
