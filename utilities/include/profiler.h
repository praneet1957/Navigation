#ifndef PROFILER_H
#define PROFILER_H

#include <chrono>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <ostream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

class Profiler {
public:
    static std::shared_ptr<Profiler> getInstance();

    void start(const std::string& name);
    void stop(const std::string& name);
    void printSummary(std::ostream& output) const;

private:
    Profiler() = default;
    using Clock = std::chrono::steady_clock;
    using TimerKey = std::pair<std::thread::id, std::string>;

    struct Statistics {
        std::uint64_t calls = 0;
        double total_ms = 0.0;
        double min_ms = std::numeric_limits<double>::infinity();
        double max_ms = 0.0;
    };

    mutable std::mutex mutex_;
    std::map<TimerKey, std::vector<Clock::time_point>> active_;
    std::map<std::string, Statistics> statistics_;
};

#endif
