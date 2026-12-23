// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Optional CPU wall-time boundaries. Nested and overlapping scopes are not
// additive; these diagnostics include waits and do not qualify throughput.
// Each line also reports the calling thread's CPU time (cpu_ms), so waits
// show as the difference. OVR_PROFILE_NATIVE_PHASES=summary instead keeps
// sums in memory and prints per-step means every 500 "attached" scopes, so
// the measurement does not perturb the step it measures. summary:N prints
// every N scopes instead (a perf run's last window is then steady state; the
// default window of 500 includes the scene load).
#pragma once
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#if !defined(_WIN32)
#include <time.h>
#endif

namespace ovr::detail {
class WallProfile {
public:
    WallProfile(const char* scope, uint64_t id) : scope_(scope), id_(id) {
        const char* setting = std::getenv("OVR_PROFILE_NATIVE_PHASES");
        summary_ = setting && std::strncmp(setting, "summary", 7) == 0 &&
                   (setting[7] == 0 || setting[7] == ':');
        enabled_ = summary_ || (setting && std::strcmp(setting, "1") == 0);
        if (enabled_) {
            start_ = last_ = Clock::now();
            cpuStart_ = cpuLast_ = threadCpu();
        }
    }
    ~WallProfile() {
        if (enabled_) {
            mark("finish");
            const double wall = milliseconds(Clock::now()-start_), cpu = threadCpu() - cpuStart_;
            if (summary_) {
                accumulate("TOTAL", wall, cpu);
                if (std::strcmp(scope_, "attached") == 0) flushSummary();
                return;
            }
            std::fprintf(stderr, "OVRWALL scope=%s id=%llu total_ms=%.6f cpu_ms=%.6f\n",
                scope_, static_cast<unsigned long long>(id_), wall, cpu);
        }
    }
    void mark(const char* phase) {
        if (!enabled_) return;
        const auto now = Clock::now();
        const double cpu = threadCpu();
        if (summary_)
            accumulate(phase, milliseconds(now-last_), cpu - cpuLast_);
        else
            std::fprintf(stderr, "OVRWALL scope=%s id=%llu phase=%s ms=%.6f cpu_ms=%.6f\n",
                scope_, static_cast<unsigned long long>(id_), phase, milliseconds(now-last_), cpu - cpuLast_);
        last_ = now;
        cpuLast_ = cpu;
    }
    bool enabled() const { return enabled_; }
private:
    using Clock = std::chrono::steady_clock;
    static double milliseconds(Clock::duration duration) {
        return std::chrono::duration<double, std::milli>(duration).count();
    }
    static double threadCpu() {
#if !defined(_WIN32)
        timespec value{};
        clock_gettime(CLOCK_THREAD_CPUTIME_ID, &value);
        return double(value.tv_sec) * 1e3 + double(value.tv_nsec) * 1e-6;
#else
        return 0;
#endif
    }
    struct Sums { double wall{}, cpu{}; };
    struct Summary {
        std::mutex mutex;
        std::map<std::pair<std::string, std::string>, Sums> sums;
        unsigned steps{};
    };
    static Summary& summary() {
        static Summary* instance = new Summary; // Leaked: scopes may end during exit.
        return *instance;
    }
    void accumulate(const char* phase, double wall, double cpu) {
        auto& s = summary();
        std::lock_guard lock(s.mutex);
        auto& entry = s.sums[{scope_, phase}];
        entry.wall += wall;
        entry.cpu += cpu;
    }
    static void flushSummary() {
        auto& s = summary();
        std::lock_guard lock(s.mutex);
        static const unsigned window = [] {
            const char* setting = std::getenv("OVR_PROFILE_NATIVE_PHASES");
            const char* colon = setting ? std::strchr(setting, ':') : nullptr;
            const long value = colon ? std::strtol(colon + 1, nullptr, 10) : 500;
            return unsigned(value > 0 ? value : 500);
        }();
        if (++s.steps < window) return;
        for (const auto& [key, sums] : s.sums)
            std::fprintf(stderr, "OVRWALLSUMMARY steps=%u scope=%s phase=%s ms=%.4f cpu_ms=%.4f\n", s.steps,
                         key.first.c_str(), key.second.c_str(), sums.wall / s.steps, sums.cpu / s.steps);
        s.sums.clear();
        s.steps = 0;
    }
    const char* scope_;
    uint64_t id_;
    bool enabled_{}, summary_{};
    Clock::time_point start_{}, last_{};
    double cpuStart_{}, cpuLast_{};
};
} // namespace ovr::detail
