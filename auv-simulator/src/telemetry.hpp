// Telemetry bus (Observer pattern)
//
// Producers publish Samples (and free-text events) on the bus without
// knowing who listens; observers subscribe and unsubscribe at will. The
// bus does not own its observers: an observer must outlive its
// subscription (Subscription below ties the two together with RAII)
//
// Re-entrancy: publish() iterates over a snapshot of the subscribers and
// checks, before each call, that the observer is still subscribed. So an
// observer may unsubscribe itself or another one from inside a callback
// (the removed one is not called afterwards). An observer subscribed
// during a publish starts receiving with the next publish

#ifndef TELEMETRY_HPP
#define TELEMETRY_HPP

#include <cstddef>
#include <string>
#include <vector>

#include "sample.hpp"

class Observer {
public:
    virtual ~Observer() = default;
    virtual void onSample(const Sample& sample) = 0;
    // Optional: notable moments (phase changes, aborts). Ignored by default
    virtual void onEvent(int /*tick*/, const std::string& /*message*/) {}
};

class TelemetryBus {
public:
    // Subscribing twice is a no-op
    void subscribe(Observer& observer);
    // Unsubscribing an unknown observer is a no-op
    void unsubscribe(Observer& observer);

    void publish(const Sample& sample);
    void publishEvent(int tick, const std::string& message);

    std::size_t observerCount() const { return observers_.size(); }

private:
    bool isSubscribed(const Observer* observer) const;

    std::vector<Observer*> observers_;
};

// Unsubscribes on destruction. Move-only. The bus must outlive it
class Subscription {
public:
    Subscription(TelemetryBus& bus, Observer& observer);
    ~Subscription();

    Subscription(const Subscription&) = delete;
    Subscription& operator=(const Subscription&) = delete;
    Subscription(Subscription&& other) noexcept;
    Subscription& operator=(Subscription&& other) noexcept;

private:
    void release();

    TelemetryBus* bus_;
    Observer* observer_;
};

#endif
