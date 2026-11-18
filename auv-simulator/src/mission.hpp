// Mission state machine and depth-keeping controller
//
// - DepthController: PID on the filtered depth, with a saturated output
//   and conditional-integration anti-windup
// - Mission: explicit state machine (Idle -> Descend -> Hold -> Ascend ->
//   Surface, with Abort reachable from any running phase). The caller
//   feeds it one filtered depth per tick and applies the command it
//   returns; the Mission knows nothing about sensors or vehicle
//
// Sign convention: positive command = descend, negative = ascend,
// normalised to [-1, 1] (fraction of the available thrust)

#ifndef MISSION_HPP
#define MISSION_HPP

enum class Phase { Idle, Descend, Hold, Ascend, Surface, Abort };

const char* toString(Phase phase);

// The whole transition table lives here, in one place. Surface and Abort
// are terminal
bool isAllowedTransition(Phase from, Phase to);

enum class AbortReason { None, SensorFault, DepthLimit };

const char* toString(AbortReason reason);

struct PidConfig {
    double kp = 0.9;
    double ki = 0.05;
    double kd = 1.6;
    double outMin = -1.0;
    double outMax = 1.0;
};

// PID with derivative on the measurement (a setpoint step does not kick
// the output) and anti-windup by conditional integration: the integral
// stops growing while the output is saturated AND the error keeps
// pushing it further into saturation. Without it, a long descent at full
// thrust would load the integral with a huge value that then has to be
// "unwound" by overshooting the target
class DepthController {
public:
    // Throws std::invalid_argument if outMin >= outMax
    explicit DepthController(const PidConfig& config = {});

    // Throws std::invalid_argument if dt <= 0
    double update(double setpoint, double measurement, double dt);

    void reset();
    // Current integral contribution, in output units (for tests/diagnosis)
    double integral() const { return integral_; }

private:
    PidConfig config_;
    double integral_ = 0.0;
    double previous_ = 0.0;
    bool hasPrevious_ = false;
};

struct MissionConfig {
    double targetDepth = 10.0;   // m
    double tolerance = 0.25;     // m, band around the target that counts as "reached"
    double maxDepth = 15.0;      // m, deeper than this: abort
    double surfaceDepth = 0.3;   // m, shallower than this counts as surfaced
    int settleTicks = 10;        // consecutive ticks in the band before Hold
    int holdTicks = 200;         // ticks spent holding before the ascent
    double ascentRate = 0.5;     // m/s, rate at which the ascent setpoint moves up
};

struct MissionInput {
    double depth = 0.0;          // filtered depth, m
    bool sensorFault = false;    // the sensor watchdog tripped
};

class Mission {
public:
    explicit Mission(const MissionConfig& mission = {}, const PidConfig& pid = {});

    // Idle -> Descend; ignored in any other phase
    void start();

    // Advances the state machine by one tick and returns the command
    // for that tick. Throws std::invalid_argument if dt <= 0
    double step(const MissionInput& input, double dt);

    Phase phase() const { return phase_; }
    AbortReason abortReason() const { return abortReason_; }
    bool finished() const { return phase_ == Phase::Surface || phase_ == Phase::Abort; }
    const DepthController& controller() const { return controller_; }

private:
    void transitionTo(Phase next);
    void abort(AbortReason reason);
    void updatePhase(const MissionInput& input);
    double commandFor(const MissionInput& input, double dt);

    MissionConfig config_;
    DepthController controller_;
    Phase phase_ = Phase::Idle;
    AbortReason abortReason_ = AbortReason::None;
    int settledTicks_ = 0;
    int heldTicks_ = 0;
    double ascentSetpoint_ = 0.0;
};

// Counts consecutive implausible raw depth readings (non-finite or out of
// the physical range). An isolated spike is left to the median filter; a
// sensor that keeps returning garbage trips the watchdog
class SensorWatchdog {
public:
    SensorWatchdog(double minPlausible, double maxPlausible, int tripAfter);

    // Returns true once tripped; stays tripped
    bool update(double raw);
    bool tripped() const { return tripped_; }

private:
    double min_;
    double max_;
    int tripAfter_;
    int consecutive_ = 0;
    bool tripped_ = false;
};

#endif
