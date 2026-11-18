#include "catch.hpp"

#include <sstream>
#include <string>
#include <vector>

#include "../src/observers.hpp"
#include "../src/telemetry.hpp"

namespace {

Sample makeSample(int tick, const std::string& sensor = "depth", double raw = 1.0,
                  double value = 1.0) {
    Sample s;
    s.tick = tick;
    s.sensor = sensor;
    s.unit = "m";
    s.raw = raw;
    s.value = value;
    return s;
}

struct Counter : Observer {
    std::vector<int> ticks;
    std::vector<std::string> events;
    void onSample(const Sample& s) override { ticks.push_back(s.tick); }
    void onEvent(int, const std::string& m) override { events.push_back(m); }
};

// Unsubscribes `target` (possibly itself) when it receives its first sample
struct Unsubscriber : Observer {
    TelemetryBus& bus;
    Observer* target;
    int received = 0;
    Unsubscriber(TelemetryBus& b, Observer* t) : bus(b), target(t) {}
    void onSample(const Sample&) override {
        ++received;
        if (target != nullptr) bus.unsubscribe(*target);
    }
};

}  // namespace

TEST_CASE("Bus: publish reaches every subscriber, in subscription order") {
    TelemetryBus bus;
    Counter a, b;
    bus.subscribe(a);
    bus.subscribe(b);
    bus.publish(makeSample(1));
    bus.publish(makeSample(2));
    REQUIRE(a.ticks == std::vector<int>{1, 2});
    REQUIRE(b.ticks == std::vector<int>{1, 2});
}

TEST_CASE("Bus: events are delivered separately from samples") {
    TelemetryBus bus;
    Counter a;
    bus.subscribe(a);
    bus.publishEvent(3, "hello");
    REQUIRE(a.events == std::vector<std::string>{"hello"});
    REQUIRE(a.ticks.empty());
}

TEST_CASE("Bus: subscribing twice does not duplicate deliveries") {
    TelemetryBus bus;
    Counter a;
    bus.subscribe(a);
    bus.subscribe(a);
    REQUIRE(bus.observerCount() == 1);
    bus.publish(makeSample(1));
    REQUIRE(a.ticks.size() == 1);
}

TEST_CASE("Bus: an unsubscribed observer stops receiving; unknown unsubscribe is a no-op") {
    TelemetryBus bus;
    Counter a, b, stranger;
    bus.subscribe(a);
    bus.subscribe(b);
    bus.publish(makeSample(1));
    bus.unsubscribe(a);
    bus.unsubscribe(stranger);
    bus.publish(makeSample(2));
    REQUIRE(a.ticks == std::vector<int>{1});
    REQUIRE(b.ticks == std::vector<int>{1, 2});
}

TEST_CASE("Bus: publishing with no subscriber is harmless") {
    TelemetryBus bus;
    bus.publish(makeSample(1));
    bus.publishEvent(1, "nobody listens");
    REQUIRE(bus.observerCount() == 0);
}

TEST_CASE("Bus: an observer may unsubscribe itself during publish") {
    TelemetryBus bus;
    Counter before, after;
    Unsubscriber selfRemoving(bus, nullptr);
    selfRemoving.target = &selfRemoving;
    bus.subscribe(before);
    bus.subscribe(selfRemoving);
    bus.subscribe(after);

    bus.publish(makeSample(1));
    bus.publish(makeSample(2));

    REQUIRE(selfRemoving.received == 1);
    // The neighbours were neither skipped nor called twice
    REQUIRE(before.ticks == std::vector<int>{1, 2});
    REQUIRE(after.ticks == std::vector<int>{1, 2});
}

TEST_CASE("Bus: an observer removed by an earlier one is not called in that publish") {
    TelemetryBus bus;
    Counter victim;
    Unsubscriber remover(bus, &victim);
    bus.subscribe(remover);
    bus.subscribe(victim);

    bus.publish(makeSample(1));
    REQUIRE(victim.ticks.empty());
    REQUIRE(bus.observerCount() == 1);
}

TEST_CASE("Bus: an observer subscribed during publish starts with the next one") {
    TelemetryBus bus;
    Counter late;
    struct Subscriber : Observer {
        TelemetryBus& bus;
        Observer& newcomer;
        Subscriber(TelemetryBus& b, Observer& n) : bus(b), newcomer(n) {}
        void onSample(const Sample&) override { bus.subscribe(newcomer); }
    } subscriber(bus, late);
    bus.subscribe(subscriber);

    bus.publish(makeSample(1));
    REQUIRE(late.ticks.empty());
    bus.publish(makeSample(2));
    REQUIRE(late.ticks == std::vector<int>{2});
}

TEST_CASE("Subscription: RAII unsubscribes on scope exit") {
    TelemetryBus bus;
    Counter a;
    {
        Subscription sub(bus, a);
        REQUIRE(bus.observerCount() == 1);
        bus.publish(makeSample(1));
    }
    REQUIRE(bus.observerCount() == 0);
    bus.publish(makeSample(2));
    REQUIRE(a.ticks == std::vector<int>{1});
}

TEST_CASE("Subscription: moving transfers ownership, no double unsubscribe") {
    TelemetryBus bus;
    Counter a;
    Counter b;
    {
        Subscription outer(bus, b);
        {
            Subscription inner(bus, a);
            Subscription moved(std::move(inner));
            REQUIRE(bus.observerCount() == 2);
        }   // `moved` dies, `inner` is empty
        REQUIRE(bus.observerCount() == 1);

        Subscription target(bus, a);
        target = std::move(outer);   // releases a, takes over b
        REQUIRE(bus.observerCount() == 1);
        bus.publish(makeSample(5));
        REQUIRE(b.ticks == std::vector<int>{5});
        REQUIRE(a.ticks.empty());
    }
    REQUIRE(bus.observerCount() == 0);
}

TEST_CASE("CsvObserver: header, then one row per sample, events ignored") {
    std::ostringstream out;
    CsvObserver csv(out);
    csv.onSample(makeSample(3, "depth", 999.0, 10.5));
    csv.onEvent(3, "ignored");
    REQUIRE(out.str() == "tick,sensor,unit,raw,value\n3,depth,m,999,10.5\n");
}

TEST_CASE("ConsoleObserver: logs every period-th tick and all events") {
    std::ostringstream out;
    ConsoleObserver console(out, 10, 0.1);
    console.onSample(makeSample(5));
    REQUIRE(out.str().empty());
    console.onSample(makeSample(10, "depth", 3.0, 2.5));
    const std::string line = out.str();
    REQUIRE(line.find("1.0 s") != std::string::npos);
    REQUIRE(line.find("depth") != std::string::npos);
    REQUIRE(line.find("2.50") != std::string::npos);

    console.onEvent(12, "phase Hold -> Ascend");
    REQUIRE(out.str().find("** phase Hold -> Ascend") != std::string::npos);
}
