#include "mission.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace {
constexpr double kSurfaceOvershoot = 0.5;   // m above the surface the ascent aims at
}

const char* toString(Phase phase) {
    switch (phase) {
        case Phase::Idle:    return "Idle";
        case Phase::Descend: return "Descend";
        case Phase::Hold:    return "Hold";
        case Phase::Ascend:  return "Ascend";
        case Phase::Surface: return "Surface";
        case Phase::Abort:   return "Abort";
    }
    return "?";
}

const char* toString(AbortReason reason) {
    switch (reason) {
        case AbortReason::None:        return "none";
        case AbortReason::SensorFault: return "sensor fault";
        case AbortReason::DepthLimit:  return "depth limit";
    }
    return "?";
}

bool isAllowedTransition(Phase from, Phase to) {
    switch (from) {
        case Phase::Idle:    return to == Phase::Descend;
        case Phase::Descend: return to == Phase::Hold || to == Phase::Abort;
        case Phase::Hold:    return to == Phase::Ascend || to == Phase::Abort;
        case Phase::Ascend:  return to == Phase::Surface || to == Phase::Abort;
        case Phase::Surface:
        case Phase::Abort:   return false;   // terminal
    }
    return false;
}

// ---- DepthController ------------------------------------------------------

DepthController::DepthController(const PidConfig& config) : config_(config) {
    if (config_.outMin >= config_.outMax) {
        throw std::invalid_argument("PidConfig: outMin must be below outMax");
    }
}

double DepthController::update(double setpoint, double measurement, double dt) {
    if (dt <= 0.0) {
        throw std::invalid_argument("DepthController: dt must be positive");
    }
    const double error = setpoint - measurement;
    const double p = config_.kp * error;
    const double d = hasPrevious_ ? -config_.kd * (measurement - previous_) / dt : 0.0;
    previous_ = measurement;
    hasPrevious_ = true;

    const double candidate = integral_ + config_.ki * error * dt;
    const double unsaturated = p + candidate + d;
    const bool pushesFurtherUp = unsaturated > config_.outMax && error > 0.0;
    const bool pushesFurtherDown = unsaturated < config_.outMin && error < 0.0;
    if (!pushesFurtherUp && !pushesFurtherDown) {
        integral_ = std::clamp(candidate, config_.outMin, config_.outMax);
    }
    return std::clamp(p + integral_ + d, config_.outMin, config_.outMax);
}

void DepthController::reset() {
    integral_ = 0.0;
    previous_ = 0.0;
    hasPrevious_ = false;
}

// ---- Mission --------------------------------------------------------------

Mission::Mission(const MissionConfig& mission, const PidConfig& pid)
    : config_(mission), controller_(pid) {}

void Mission::start() {
    if (phase_ == Phase::Idle) {
        controller_.reset();
        transitionTo(Phase::Descend);
    }
}

void Mission::transitionTo(Phase next) {
    if (!isAllowedTransition(phase_, next)) {
        throw std::logic_error(std::string("illegal transition ") + toString(phase_) +
                               " -> " + toString(next));
    }
    phase_ = next;
    if (next == Phase::Ascend) ascentSetpoint_ = config_.targetDepth;
    settledTicks_ = 0;
    heldTicks_ = 0;
}

void Mission::abort(AbortReason reason) {
    abortReason_ = reason;
    transitionTo(Phase::Abort);
}

double Mission::step(const MissionInput& input, double dt) {
    if (dt <= 0.0) {
        throw std::invalid_argument("Mission: dt must be positive");
    }
    updatePhase(input);
    return commandFor(input, dt);
}

void Mission::updatePhase(const MissionInput& input) {
    const bool running = phase_ == Phase::Descend || phase_ == Phase::Hold ||
                         phase_ == Phase::Ascend;
    if (running) {
        if (input.sensorFault) return abort(AbortReason::SensorFault);
        if (input.depth > config_.maxDepth) return abort(AbortReason::DepthLimit);
    }

    switch (phase_) {
        case Phase::Descend:
            if (std::abs(input.depth - config_.targetDepth) <= config_.tolerance) {
                if (++settledTicks_ >= config_.settleTicks) transitionTo(Phase::Hold);
            } else {
                settledTicks_ = 0;
            }
            break;
        case Phase::Hold:
            if (++heldTicks_ >= config_.holdTicks) transitionTo(Phase::Ascend);
            break;
        case Phase::Ascend:
            if (input.depth <= config_.surfaceDepth) transitionTo(Phase::Surface);
            break;
        case Phase::Idle:
        case Phase::Surface:
        case Phase::Abort:
            break;
    }
}

double Mission::commandFor(const MissionInput& input, double dt) {
    switch (phase_) {
        case Phase::Descend:
        case Phase::Hold:
            return controller_.update(config_.targetDepth, input.depth, dt);
        case Phase::Ascend:
            // The setpoint slides up to slightly above the surface so the
            // approach is not asymptotic (a PID never quite reaches 0)
            ascentSetpoint_ = std::max(ascentSetpoint_ - config_.ascentRate * dt,
                                       -kSurfaceOvershoot);
            return controller_.update(ascentSetpoint_, input.depth, dt);
        case Phase::Abort:
            return -1.0;   // full ascent, open loop: no trust left in the sensor
        case Phase::Idle:
        case Phase::Surface:
            return 0.0;
    }
    return 0.0;
}

// ---- SensorWatchdog -------------------------------------------------------

SensorWatchdog::SensorWatchdog(double minPlausible, double maxPlausible, int tripAfter)
    : min_(minPlausible), max_(maxPlausible), tripAfter_(tripAfter) {}

bool SensorWatchdog::update(double raw) {
    const bool plausible = std::isfinite(raw) && raw >= min_ && raw <= max_;
    consecutive_ = plausible ? 0 : consecutive_ + 1;
    if (consecutive_ >= tripAfter_) tripped_ = true;
    return tripped_;
}
