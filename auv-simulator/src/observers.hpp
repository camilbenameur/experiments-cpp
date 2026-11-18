// The two telemetry observers of the simulator. They write to a
// std::ostream they do not own, which keeps them testable with a
// std::ostringstream and leaves file handling (and its errors) to main

#ifndef OBSERVERS_HPP
#define OBSERVERS_HPP

#include <ostream>

#include "telemetry.hpp"

// Human-readable log: one line every `period` ticks per sensor, plus
// every event
class ConsoleObserver : public Observer {
public:
    // period is clamped to >= 1; dt converts ticks to seconds for display
    ConsoleObserver(std::ostream& out, int period, double dt);
    void onSample(const Sample& sample) override;
    void onEvent(int tick, const std::string& message) override;

private:
    std::ostream& out_;
    int period_;
    double dt_;
};

// One CSV row per sample: tick,sensor,unit,raw,value. Events are ignored
class CsvObserver : public Observer {
public:
    explicit CsvObserver(std::ostream& out);   // writes the header
    void onSample(const Sample& sample) override;

private:
    std::ostream& out_;
};

#endif
