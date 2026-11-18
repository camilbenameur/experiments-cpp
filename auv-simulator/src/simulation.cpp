#include "simulation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "filter.hpp"
#include "sensor_factory.hpp"
#include "sensors.hpp"

namespace {

constexpr std::size_t kDepthFilterWindow = 5;
constexpr std::size_t kTemperatureFilterWindow = 3;
constexpr double kMinPlausibleDepth = -1.0;     // m
constexpr double kMaxPlausibleDepth = 500.0;    // m
constexpr int kWatchdogTripAfter = 3;           // consecutive implausible readings

// A channel = a sensor and its own filter. A non-finite raw value is kept
// out of the filter (it would poison the whole window): the previous
// filtered value is held instead
class Channel {
public:
    Channel(const char* type, std::unique_ptr<Filter> filter)
        : sensor_(makeSensor(type)), filter_(std::move(filter)) {}

    Sample measure(const Environment& env, int tick, bool forceFault) {
        double raw = sensor_->read(env, tick);
        if (forceFault) raw = std::numeric_limits<double>::quiet_NaN();
        if (std::isfinite(raw)) last_ = filter_->apply(raw);
        Sample s;
        s.tick = tick;
        s.sensor = sensor_->name();
        s.unit = sensor_->unit();
        s.raw = raw;
        s.value = last_;
        return s;
    }

private:
    std::unique_ptr<Sensor> sensor_;
    std::unique_ptr<Filter> filter_;
    double last_ = 0.0;
};

bool isTerminal(const Mission& mission, double trueDepth, double surfaceDepth) {
    if (mission.phase() == Phase::Surface) return true;
    return mission.phase() == Phase::Abort && trueDepth <= surfaceDepth;
}

}  // namespace

SimulationResult runSimulation(const SimulationConfig& config, TelemetryBus& bus) {
    if (config.dt <= 0.0) throw std::invalid_argument("simulation: dt must be positive");

    Channel depth(kDepthSensorName, std::make_unique<MedianFilter>(kDepthFilterWindow));
    Channel temperature(kTemperatureSensorName,
                        std::make_unique<MovingAverageFilter>(kTemperatureFilterWindow));
    SensorWatchdog watchdog(kMinPlausibleDepth, kMaxPlausibleDepth, kWatchdogTripAfter);
    Mission mission(config.mission, config.pid);
    VehicleModel vehicle(config.vehicle, config.seed);

    SimulationResult result;
    mission.start();
    bus.publishEvent(0, std::string("mission start, target ") +
                            std::to_string(config.mission.targetDepth) + " m");

    for (int tick = 0; tick < config.maxTicks; ++tick) {
        Environment env;
        env.depth = vehicle.depth();
        const bool fault = config.faultAtTick >= 0 && tick >= config.faultAtTick;

        const Sample depthSample = depth.measure(env, tick, fault);
        const Sample tempSample = temperature.measure(env, tick, false);
        const bool tripped = watchdog.update(depthSample.raw);

        const Phase before = mission.phase();
        const double command = mission.step({depthSample.value, tripped}, config.dt);
        if (mission.phase() != before) {
            std::string msg = std::string("phase ") + toString(before) + " -> " +
                              toString(mission.phase());
            if (mission.phase() == Phase::Abort) {
                msg += std::string(" (") + toString(mission.abortReason()) + ")";
            }
            bus.publishEvent(tick, msg);
            if (mission.phase() == Phase::Hold) result.holdStartTick = tick;
            if (before == Phase::Hold) result.holdEndTick = tick;
        }

        Sample thrust;
        thrust.tick = tick;
        thrust.sensor = "thrust";
        thrust.unit = "%";
        thrust.raw = thrust.value = command * 100.0;
        bus.publish(depthSample);
        bus.publish(tempSample);
        bus.publish(thrust);

        if (mission.phase() == Phase::Hold) {
            result.maxHoldError = std::max(
                result.maxHoldError, std::abs(env.depth - config.mission.targetDepth));
        }
        result.maxDepth = std::max(result.maxDepth, env.depth);

        vehicle.step(command, config.dt);
        result.ticks = tick + 1;
        if (isTerminal(mission, vehicle.depth(), config.mission.surfaceDepth)) break;
    }

    result.finalPhase = mission.phase();
    result.abortReason = mission.abortReason();
    result.finalDepth = vehicle.depth();
    bus.publishEvent(result.ticks, std::string("mission ended in ") + toString(result.finalPhase));
    return result;
}
