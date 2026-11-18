#include "observers.hpp"

#include <algorithm>
#include <iomanip>

ConsoleObserver::ConsoleObserver(std::ostream& out, int period, double dt)
    : out_(out), period_(std::max(period, 1)), dt_(dt) {}

void ConsoleObserver::onSample(const Sample& sample) {
    if (sample.tick % period_ != 0) return;
    out_ << "t=" << std::fixed << std::setprecision(1) << std::setw(6)
         << sample.tick * dt_ << " s  " << std::left << std::setw(12) << sample.sensor
         << std::right << std::setprecision(2) << "raw=" << std::setw(8) << sample.raw
         << "  filtered=" << std::setw(7) << sample.value << ' ' << sample.unit << '\n';
}

void ConsoleObserver::onEvent(int tick, const std::string& message) {
    out_ << "t=" << std::fixed << std::setprecision(1) << std::setw(6) << tick * dt_
         << " s  ** " << message << '\n';
}

CsvObserver::CsvObserver(std::ostream& out) : out_(out) {
    out_ << "tick,sensor,unit,raw,value\n";
}

void CsvObserver::onSample(const Sample& sample) {
    out_ << sample.tick << ',' << sample.sensor << ',' << sample.unit << ','
         << std::setprecision(6) << sample.raw << ',' << sample.value << '\n';
}
