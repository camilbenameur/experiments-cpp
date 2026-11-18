// One simulated mission: sensors (from the factory) -> filters ->
// watchdog -> Mission -> vehicle model, with everything published on the
// telemetry bus. Deterministic: the only randomness is the vehicle's
// seeded disturbance, and the time step is fixed

#ifndef SIMULATION_HPP
#define SIMULATION_HPP

#include <cstdint>

#include "mission.hpp"
#include "telemetry.hpp"
#include "vehicle.hpp"

struct SimulationConfig {
    std::uint32_t seed = 1;
    double dt = 0.1;               // s, fixed time step
    int maxTicks = 3000;           // safety stop (5 min of simulated time)
    int faultAtTick = -1;          // >= 0: the depth sensor returns NaN from this tick
    MissionConfig mission;
    PidConfig pid;
    VehicleParams vehicle;
};

struct SimulationResult {
    Phase finalPhase = Phase::Idle;
    AbortReason abortReason = AbortReason::None;
    int ticks = 0;                 // ticks simulated
    int holdStartTick = -1;        // tick at which Hold began, -1 if never
    int holdEndTick = -1;          // tick at which Hold ended, -1 if never
    double finalDepth = 0.0;
    double maxDepth = 0.0;         // deepest true depth reached
    double maxHoldError = 0.0;     // worst |depth - target| during Hold
};

// Runs until the mission is finished (Surface, or Abort once back at the
// surface) or maxTicks is reached. Throws std::invalid_argument if dt <= 0
SimulationResult runSimulation(const SimulationConfig& config, TelemetryBus& bus);

#endif
