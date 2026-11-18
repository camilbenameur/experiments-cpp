// AUV mission simulator: descend to a target depth, hold, ascend
//
//   auv_sim [--seed N] [--csv FILE] [--fault-at TICK]
//
// Wires the telemetry observers (console log, optional CSV file) onto the
// bus and runs one deterministic mission: same seed, same output

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "observers.hpp"
#include "simulation.hpp"
#include "telemetry.hpp"

namespace {

constexpr int kConsolePeriod = 10;   // ticks between console lines (1 s)

struct Options {
    SimulationConfig sim;
    std::string csvPath;
};

int parseInt(const std::string& flag, const std::string& text) {
    try {
        std::size_t used = 0;
        const long long v = std::stoll(text, &used);
        if (used != text.size() || v < 0 || v > 2147483647LL) throw std::out_of_range(flag);
        return static_cast<int>(v);
    } catch (const std::exception&) {
        throw std::invalid_argument(flag + " expects a non-negative integer, got '" + text + "'");
    }
}

Options parseArgs(int argc, char** argv) {
    Options opts;
    for (int i = 1; i < argc; ++i) {
        const std::string flag = argv[i];
        if (i + 1 >= argc) throw std::invalid_argument("missing value for " + flag);
        const std::string value = argv[++i];
        if (flag == "--seed") opts.sim.seed = static_cast<std::uint32_t>(parseInt(flag, value));
        else if (flag == "--csv") opts.csvPath = value;
        else if (flag == "--fault-at") opts.sim.faultAtTick = parseInt(flag, value);
        else throw std::invalid_argument("unknown option " + flag);
    }
    return opts;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options opts = parseArgs(argc, argv);

        TelemetryBus bus;
        ConsoleObserver console(std::cout, kConsolePeriod, opts.sim.dt);
        Subscription consoleSub(bus, console);

        std::ofstream csvFile;
        std::unique_ptr<CsvObserver> csv;
        std::unique_ptr<Subscription> csvSub;
        if (!opts.csvPath.empty()) {
            csvFile.open(opts.csvPath);
            if (!csvFile) throw std::runtime_error("cannot open " + opts.csvPath);
            csv = std::make_unique<CsvObserver>(csvFile);
            csvSub = std::make_unique<Subscription>(bus, *csv);
        }

        const SimulationResult r = runSimulation(opts.sim, bus);
        std::cout << std::fixed << std::setprecision(2) << "final phase " << toString(r.finalPhase) << ", max depth " << r.maxDepth
                  << " m, worst error while holding " << r.maxHoldError << " m\n";
        return r.finalPhase == Phase::Surface ? EXIT_SUCCESS : 2;
    } catch (const std::exception& e) {
        std::cerr << "auv_sim: " << e.what() << "\n"
                  << "usage: auv_sim [--seed N] [--csv FILE] [--fault-at TICK]\n";
        return 1;
    }
}
