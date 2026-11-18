// Simple vertical dynamics of the vehicle, the "plant" the controller acts on
//
//   acceleration = thrustAccel * command + buoyancyBias - drag * velocity + noise
//
// The slightly positive buoyancy (negative bias) means the vehicle must
// keep pushing down to hold a depth: this is what the integral term
// compensates. The noise is a seeded, uniform disturbance (a stand-in for
// currents). The generator is std::mt19937 with a hand-written mapping to
// [-1, 1], whose output is the same on every standard library, unlike
// std::*_distribution

#ifndef VEHICLE_HPP
#define VEHICLE_HPP

#include <cstdint>
#include <random>

struct VehicleParams {
    double thrustAccel = 0.8;      // m/s^2 at command = 1
    double drag = 0.8;             // 1/s, linear
    double buoyancyBias = -0.1;    // m/s^2, negative = tends to rise
    double disturbance = 0.05;     // m/s^2, amplitude of the uniform noise
};

class VehicleModel {
public:
    VehicleModel(const VehicleParams& params, std::uint32_t seed);

    // command in [-1, 1] (clamped); semi-implicit Euler step
    void step(double command, double dt);

    double depth() const { return depth_; }
    double velocity() const { return velocity_; }

private:
    double noise();

    VehicleParams params_;
    std::mt19937 rng_;
    double depth_ = 0.0;      // m, never negative: the surface is a floor
    double velocity_ = 0.0;   // m/s, positive = descending
};

#endif
