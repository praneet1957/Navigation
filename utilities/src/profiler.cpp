#include "profiler.h"

#include <algorithm>
#include <iomanip>
#include <sstream>
#include <stdexcept>

std::shared_ptr<Profiler> Profiler::getInstance() {
    static const auto instance =
        std::shared_ptr<Profiler>(new Profiler());
    return instance;
}

void Profiler::start(const std::string& name) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& stack = active_[{std::this_thread::get_id(), name}];
    stack.push_back(Clock::now());
}

void Profiler::stop(const std::string& name) {
    const auto end = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    const TimerKey key{std::this_thread::get_id(), name};
    auto it = active_.find(key);

    if (it == active_.end() || it->second.empty()) {
        throw std::logic_error(
            "Profiler::stop without matching start: " + name);
    }

    const auto start = it->second.back();
    it->second.pop_back();
    if (it->second.empty()) {
        active_.erase(it);
    }

    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(end - start).count();

    auto& stats = statistics_[name];
    ++stats.calls;
    stats.total_ms += elapsed_ms;
    stats.min_ms = std::min(stats.min_ms, elapsed_ms);
    stats.max_ms = std::max(stats.max_ms, elapsed_ms);
}

void Profiler::printSummary(std::ostream& output) const {
    std::map<std::string, Statistics> snapshot;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        snapshot = statistics_;
    }

    // Format outside the lock so printing does not block timer updates.
    std::ostringstream text;
    text << std::fixed << std::setprecision(4);
    text << "Function\tCalls\tTotal(ms)\tAverage(ms)"
            "\tMin(ms)\tMax(ms)\n";

    for (const auto& entry : snapshot) {
        const auto& name = entry.first;
        const auto& stats = entry.second;
        text << name << '\t'
             << stats.calls << '\t'
             << stats.total_ms << '\t'
             << stats.total_ms / stats.calls << '\t'
             << stats.min_ms << '\t'
             << stats.max_ms << '\n';
    }

    output << text.str();
}
