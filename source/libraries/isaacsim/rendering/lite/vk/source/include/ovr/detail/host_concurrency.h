// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <mutex>
#include <system_error>
#include <thread>
#include <vector>

namespace ovr::detail {
// Host threads available to CPU preparation work. WebAssembly builds without
// pthreads cannot start threads, so their work stays on the calling thread.
inline constexpr bool hostThreadsAvailable =
#if defined(__EMSCRIPTEN__) && !defined(__EMSCRIPTEN_PTHREADS__)
    false;
#else
    true;
#endif
inline unsigned hostConcurrency() noexcept {
  return hostThreadsAvailable ? std::thread::hardware_concurrency() : 1u;
}

// Run work(index) once for every index in [0, count) on the calling thread and
// up to workers - 1 started threads, each taking the next index until none is
// left. A thread that cannot start, as when a WebAssembly build's fixed thread
// pool is exhausted, leaves its indices to the others, so the work completes on
// the calling thread at worst. The first exception stops further indices and is
// rethrown once every thread has finished.
template <class Work> void forEachIndex(size_t count, unsigned workers, Work &&work) {
    std::atomic<size_t> next{0};
    std::atomic<bool> failed{false};
    std::exception_ptr error;
    std::mutex errorMutex;
    const auto participate = [&]() noexcept {
        for (size_t index = next.fetch_add(1); index < count && !failed.load();
             index = next.fetch_add(1)) {
            try {
                work(index);
            } catch (...) {
                std::lock_guard lock(errorMutex);
                if (!error) error = std::current_exception();
                failed = true;
            }
        }
    };
    std::vector<std::thread> threads;
    if (hostThreadsAvailable && workers > 1 && count > 1) {
        const size_t extra = std::min<size_t>(workers, count) - 1;
        threads.reserve(extra);
        for (size_t thread = 0; thread < extra; ++thread) {
            try {
                threads.emplace_back(participate);
            } catch (const std::system_error &) {
                break;
            }
        }
    }
    participate();
    for (auto &thread : threads) thread.join();
    if (error) std::rethrow_exception(error);
}
} // namespace ovr::detail
