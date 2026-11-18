#include "telemetry.hpp"

#include <algorithm>
#include <utility>

void TelemetryBus::subscribe(Observer& observer) {
    if (!isSubscribed(&observer)) {
        observers_.push_back(&observer);
    }
}

void TelemetryBus::unsubscribe(Observer& observer) {
    observers_.erase(std::remove(observers_.begin(), observers_.end(), &observer),
                     observers_.end());
}

bool TelemetryBus::isSubscribed(const Observer* observer) const {
    return std::find(observers_.begin(), observers_.end(), observer) != observers_.end();
}

void TelemetryBus::publish(const Sample& sample) {
    const auto snapshot = observers_;   // callbacks may modify observers_
    for (Observer* observer : snapshot) {
        if (isSubscribed(observer)) observer->onSample(sample);
    }
}

void TelemetryBus::publishEvent(int tick, const std::string& message) {
    const auto snapshot = observers_;
    for (Observer* observer : snapshot) {
        if (isSubscribed(observer)) observer->onEvent(tick, message);
    }
}

Subscription::Subscription(TelemetryBus& bus, Observer& observer)
    : bus_(&bus), observer_(&observer) {
    bus_->subscribe(*observer_);
}

Subscription::~Subscription() { release(); }

Subscription::Subscription(Subscription&& other) noexcept
    : bus_(std::exchange(other.bus_, nullptr)),
      observer_(std::exchange(other.observer_, nullptr)) {}

Subscription& Subscription::operator=(Subscription&& other) noexcept {
    if (this != &other) {
        release();
        bus_ = std::exchange(other.bus_, nullptr);
        observer_ = std::exchange(other.observer_, nullptr);
    }
    return *this;
}

void Subscription::release() {
    if (bus_ != nullptr) {
        bus_->unsubscribe(*observer_);
        bus_ = nullptr;
        observer_ = nullptr;
    }
}
