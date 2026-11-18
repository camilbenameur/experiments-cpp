#include "catch.hpp"

#include <sstream>
#include <stdexcept>

#include "../src/mission.hpp"
#include "../src/observers.hpp"
#include "../src/simulation.hpp"

namespace {

MissionConfig quickConfig() {
    MissionConfig c;
    c.targetDepth = 10.0;
    c.tolerance = 0.25;
    c.maxDepth = 15.0;
    c.settleTicks = 3;
    c.holdTicks = 5;
    return c;
}

constexpr double kDt = 0.1;

}  // namespace

// ---- transition table -----------------------------------------------------

TEST_CASE("Transitions: the allowed ones, and only those") {
    REQUIRE(isAllowedTransition(Phase::Idle, Phase::Descend));
    REQUIRE(isAllowedTransition(Phase::Descend, Phase::Hold));
    REQUIRE(isAllowedTransition(Phase::Hold, Phase::Ascend));
    REQUIRE(isAllowedTransition(Phase::Ascend, Phase::Surface));
    for (Phase p : {Phase::Descend, Phase::Hold, Phase::Ascend}) {
        REQUIRE(isAllowedTransition(p, Phase::Abort));
    }

    REQUIRE_FALSE(isAllowedTransition(Phase::Idle, Phase::Hold));
    REQUIRE_FALSE(isAllowedTransition(Phase::Idle, Phase::Abort));
    REQUIRE_FALSE(isAllowedTransition(Phase::Descend, Phase::Ascend));
    REQUIRE_FALSE(isAllowedTransition(Phase::Hold, Phase::Descend));
    REQUIRE_FALSE(isAllowedTransition(Phase::Descend, Phase::Surface));
}

TEST_CASE("Transitions: Surface and Abort are terminal") {
    for (Phase to : {Phase::Idle, Phase::Descend, Phase::Hold, Phase::Ascend,
                     Phase::Surface, Phase::Abort}) {
        REQUIRE_FALSE(isAllowedTransition(Phase::Surface, to));
        REQUIRE_FALSE(isAllowedTransition(Phase::Abort, to));
    }
}

// ---- Mission --------------------------------------------------------------

TEST_CASE("Mission: idle until started, with no command") {
    Mission m(quickConfig());
    REQUIRE(m.phase() == Phase::Idle);
    REQUIRE(m.step({5.0, false}, kDt) == Approx(0.0));
    REQUIRE(m.phase() == Phase::Idle);

    m.start();
    REQUIRE(m.phase() == Phase::Descend);
}

TEST_CASE("Mission: full nominal sequence on scripted depths") {
    Mission m(quickConfig());
    m.start();

    // Far from the target: keeps descending, pushing down
    REQUIRE(m.step({2.0, false}, kDt) > 0.0);
    REQUIRE(m.phase() == Phase::Descend);

    // In the band, but a single tick is not enough to settle
    m.step({9.9, false}, kDt);
    REQUIRE(m.phase() == Phase::Descend);
    // Leaving the band resets the settling count
    m.step({9.0, false}, kDt);
    m.step({9.9, false}, kDt);
    m.step({10.1, false}, kDt);
    REQUIRE(m.phase() == Phase::Descend);
    m.step({10.0, false}, kDt);
    REQUIRE(m.phase() == Phase::Hold);

    for (int i = 0; i < 4; ++i) m.step({10.0, false}, kDt);
    REQUIRE(m.phase() == Phase::Hold);
    m.step({10.0, false}, kDt);
    REQUIRE(m.phase() == Phase::Ascend);

    // Ascending: the command pulls up once the setpoint has moved away
    double cmd = 0.0;
    for (int i = 0; i < 20; ++i) cmd = m.step({10.0, false}, kDt);
    REQUIRE(cmd < 0.0);

    m.step({0.2, false}, kDt);
    REQUIRE(m.phase() == Phase::Surface);
    REQUIRE(m.finished());
    REQUIRE(m.abortReason() == AbortReason::None);
    REQUIRE(m.step({0.0, false}, kDt) == Approx(0.0));
}

TEST_CASE("Mission: sensor fault aborts from every running phase") {
    SECTION("while descending") {
        Mission m(quickConfig());
        m.start();
        m.step({3.0, true}, kDt);
        REQUIRE(m.phase() == Phase::Abort);
        REQUIRE(m.abortReason() == AbortReason::SensorFault);
    }
    SECTION("while holding") {
        Mission m(quickConfig());
        m.start();
        for (int i = 0; i < 3; ++i) m.step({10.0, false}, kDt);
        REQUIRE(m.phase() == Phase::Hold);
        m.step({10.0, true}, kDt);
        REQUIRE(m.phase() == Phase::Abort);
    }
    SECTION("while ascending") {
        Mission m(quickConfig());
        m.start();
        for (int i = 0; i < 8; ++i) m.step({10.0, false}, kDt);
        REQUIRE(m.phase() == Phase::Ascend);
        m.step({6.0, true}, kDt);
        REQUIRE(m.phase() == Phase::Abort);
    }
}

TEST_CASE("Mission: exceeding the depth limit aborts, with full ascent") {
    Mission m(quickConfig());
    m.start();
    m.step({15.0, false}, kDt);   // exactly at the limit: still fine
    REQUIRE(m.phase() == Phase::Descend);

    REQUIRE(m.step({15.2, false}, kDt) == Approx(-1.0));
    REQUIRE(m.phase() == Phase::Abort);
    REQUIRE(m.abortReason() == AbortReason::DepthLimit);
}

TEST_CASE("Mission: Abort is final, the mission does not recover") {
    Mission m(quickConfig());
    m.start();
    m.step({3.0, true}, kDt);
    REQUIRE(m.phase() == Phase::Abort);

    // Sensor looks healthy again, target depth in the band: still aborted
    for (int i = 0; i < 10; ++i) {
        REQUIRE(m.step({10.0, false}, kDt) == Approx(-1.0));
    }
    REQUIRE(m.phase() == Phase::Abort);
    m.start();   // start() is for Idle only
    REQUIRE(m.phase() == Phase::Abort);
}

TEST_CASE("Mission: rejects a non-positive time step") {
    Mission m(quickConfig());
    REQUIRE_THROWS_AS(m.step({0.0, false}, 0.0), std::invalid_argument);
}

// ---- DepthController ------------------------------------------------------

TEST_CASE("Controller: output is saturated to the configured range") {
    PidConfig cfg;
    DepthController c(cfg);
    REQUIRE(c.update(100.0, 0.0, kDt) == Approx(cfg.outMax));
    REQUIRE(c.update(0.0, 100.0, kDt) == Approx(cfg.outMin));
}

TEST_CASE("Controller: proportional response, and the integral removes a steady error") {
    PidConfig cfg;
    cfg.kp = 0.5;
    cfg.ki = 0.2;
    cfg.kd = 0.0;
    DepthController c(cfg);

    // Error 1 m: output = kp*1 + the first integral increment
    REQUIRE(c.update(1.0, 0.0, 1.0) == Approx(0.5 + 0.2));
    // The integral keeps growing while the error persists
    REQUIRE(c.update(1.0, 0.0, 1.0) == Approx(0.5 + 0.4));
}

TEST_CASE("Controller: derivative acts on the measurement, no kick on a setpoint step") {
    PidConfig cfg;
    cfg.kp = 0.0;
    cfg.ki = 0.0;
    cfg.kd = 1.0;
    DepthController c(cfg);
    c.update(0.0, 5.0, kDt);
    REQUIRE(c.update(0.0, 5.0, kDt) == Approx(0.0));
    REQUIRE(c.update(8.0, 5.0, kDt) == Approx(0.0));      // setpoint jump: nothing
    REQUIRE(c.update(8.0, 5.1, kDt) == Approx(-1.0));     // measurement rising: braking
}

TEST_CASE("Controller: anti-windup keeps the integral bounded under saturation") {
    PidConfig cfg;
    cfg.ki = 0.5;
    DepthController c(cfg);

    // 100 s at full saturation (error 50 m, kp*error already beyond the range)
    for (int i = 0; i < 1000; ++i) c.update(50.0, 0.0, kDt);
    REQUIRE(c.integral() <= cfg.outMax);
    // Without anti-windup the integral would be 0.5 * 50 * 100 = 2500
}

TEST_CASE("Controller: no windup means a prompt reaction when the error reverses") {
    PidConfig cfg;
    cfg.ki = 0.5;
    cfg.kd = 0.0;
    DepthController c(cfg);
    for (int i = 0; i < 1000; ++i) c.update(50.0, 0.0, kDt);   // long saturation

    // Target now just above: small positive error. The stored integral is
    // bounded, so the output leaves the upper rail at once instead of
    // staying pinned for as long as it took to build up
    double out = c.update(50.0, 49.0, kDt);
    REQUIRE(out <= cfg.outMax);
    out = c.update(50.0, 52.0, kDt);   // overshoot: error -2 m
    REQUIRE(out < 0.5);
}

TEST_CASE("Controller: integral still accumulates when the saturation helps it unwind") {
    PidConfig cfg;
    cfg.kp = 2.0;
    cfg.ki = 1.0;
    cfg.kd = 0.0;
    DepthController c(cfg);
    // Saturated high with a negative error: integrating downwards is allowed
    c.update(1.0, 0.0, 1.0);          // output saturated, integral 1.0 (clamped)
    const double before = c.integral();
    c.update(0.0, 0.1, 1.0);          // error -0.1, p = -0.2, unsaturated
    REQUIRE(c.integral() < before);
}

TEST_CASE("Controller: reset clears the state, invalid arguments are rejected") {
    DepthController c;
    for (int i = 0; i < 50; ++i) c.update(0.5, 0.0, kDt);
    REQUIRE(c.integral() > 0.0);
    c.reset();
    REQUIRE(c.integral() == Approx(0.0));

    REQUIRE_THROWS_AS(c.update(1.0, 0.0, 0.0), std::invalid_argument);
    PidConfig bad;
    bad.outMin = 1.0;
    bad.outMax = -1.0;
    REQUIRE_THROWS_AS(DepthController{bad}, std::invalid_argument);
}

// ---- SensorWatchdog -------------------------------------------------------

TEST_CASE("Watchdog: an isolated spike is tolerated, a persistent fault trips it") {
    SensorWatchdog w(-1.0, 500.0, 3);
    REQUIRE_FALSE(w.update(10.0));
    REQUIRE_FALSE(w.update(999.0));
    REQUIRE_FALSE(w.update(10.0));      // the count restarts
    REQUIRE_FALSE(w.update(999.0));
    REQUIRE_FALSE(w.update(999.0));
    REQUIRE(w.update(999.0));           // third in a row
    REQUIRE(w.update(10.0));            // stays tripped
}

TEST_CASE("Watchdog: NaN is implausible") {
    SensorWatchdog w(-1.0, 500.0, 1);
    REQUIRE(w.update(std::nan("")));
}

// ---- Whole simulation (seeded) --------------------------------------------

namespace {

struct Recorder : Observer {
    std::vector<std::string> events;
    void onSample(const Sample&) override {}
    void onEvent(int, const std::string& m) override { events.push_back(m); }
};

}  // namespace

TEST_CASE("Simulation: seeded run reaches the target, holds within tolerance, surfaces") {
    for (std::uint32_t seed : {1u, 2u, 3u}) {
        SimulationConfig cfg;
        cfg.seed = seed;
        TelemetryBus bus;
        const SimulationResult r = runSimulation(cfg, bus);

        INFO("seed " << seed);
        REQUIRE(r.finalPhase == Phase::Surface);
        REQUIRE(r.holdStartTick > 0);
        REQUIRE(r.holdEndTick - r.holdStartTick >= cfg.mission.holdTicks);
        // The glitches injected by the depth sensor (every 17 ticks) do not
        // abort the mission, and the vehicle stays in the band while holding
        REQUIRE(r.maxHoldError <= cfg.mission.tolerance);
        REQUIRE(r.maxDepth < cfg.mission.maxDepth);
        REQUIRE(r.finalDepth <= cfg.mission.surfaceDepth);
    }
}

TEST_CASE("Simulation: same seed, same telemetry, byte for byte") {
    auto run = [](std::uint32_t seed) {
        std::ostringstream csv;
        CsvObserver observer(csv);
        TelemetryBus bus;
        bus.subscribe(observer);
        SimulationConfig cfg;
        cfg.seed = seed;
        runSimulation(cfg, bus);
        return csv.str();
    };
    REQUIRE(run(7) == run(7));
    REQUIRE(run(7) != run(8));
}

TEST_CASE("Simulation: a dead depth sensor aborts the mission, which still returns to the surface") {
    SimulationConfig cfg;
    cfg.faultAtTick = 400;   // during the hold
    Recorder recorder;
    TelemetryBus bus;
    bus.subscribe(recorder);
    const SimulationResult r = runSimulation(cfg, bus);

    REQUIRE(r.finalPhase == Phase::Abort);
    REQUIRE(r.abortReason == AbortReason::SensorFault);
    REQUIRE(r.finalDepth <= cfg.mission.surfaceDepth);
    REQUIRE(r.ticks < cfg.maxTicks);

    bool abortAnnounced = false;
    for (const auto& e : recorder.events) {
        if (e.find("Abort (sensor fault)") != std::string::npos) abortAnnounced = true;
    }
    REQUIRE(abortAnnounced);
}

TEST_CASE("Simulation: a depth limit below the target aborts with DepthLimit") {
    SimulationConfig cfg;
    cfg.mission.maxDepth = 6.0;
    TelemetryBus bus;
    const SimulationResult r = runSimulation(cfg, bus);
    REQUIRE(r.finalPhase == Phase::Abort);
    REQUIRE(r.abortReason == AbortReason::DepthLimit);
    REQUIRE(r.finalDepth <= cfg.mission.surfaceDepth);
}

TEST_CASE("Simulation: rejects a non-positive time step") {
    SimulationConfig cfg;
    cfg.dt = 0.0;
    TelemetryBus bus;
    REQUIRE_THROWS_AS(runSimulation(cfg, bus), std::invalid_argument);
}
