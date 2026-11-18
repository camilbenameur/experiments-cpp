#include "vehicle.hpp"

#include <algorithm>

VehicleModel::VehicleModel(const VehicleParams& params, std::uint32_t seed)
    : params_(params), rng_(seed) {}

double VehicleModel::noise() {
    constexpr double kRange = 4294967296.0;   // 2^32, mt19937 output range
    return static_cast<double>(rng_()) / kRange * 2.0 - 1.0;
}

void VehicleModel::step(double command, double dt) {
    const double u = std::clamp(command, -1.0, 1.0);
    const double accel = params_.thrustAccel * u + params_.buoyancyBias -
                         params_.drag * velocity_ + params_.disturbance * noise();
    velocity_ += accel * dt;
    depth_ += velocity_ * dt;
    if (depth_ < 0.0) {   // the surface stops the vehicle
        depth_ = 0.0;
        velocity_ = std::max(velocity_, 0.0);
    }
}
