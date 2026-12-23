// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <ovr/detail/host_concurrency.h>
#include "parallel_ranges.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <condition_variable>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <thread>
#if defined(__linux__)
#include <sched.h>
#endif

namespace ovr::detail {
namespace {
unsigned availableParticipants() {
  unsigned count=std::clamp(ovr::detail::hostConcurrency(),1u,4u);
#if defined(__linux__)
  cpu_set_t affinity;
  if (sched_getaffinity(0,sizeof(affinity),&affinity)==0)
    count=std::min(count,std::max(1u,unsigned(CPU_COUNT(&affinity))));
#endif
  return count;
}
}
struct ParallelRanges::Impl {
  std::mutex mutex;
  std::condition_variable ready,finished;
  std::array<std::thread,3> threads;
  std::array<std::exception_ptr,4> errors;
  std::atomic<size_t> next{};
  Work work;
  size_t count{},grain{},epoch{};
  unsigned capacity{1},participants{1},pending{};
  bool stopping{};

  explicit Impl(unsigned requested) {
    const unsigned limit=std::min(requested,availableParticipants());
    for (unsigned id=1;id<limit;++id) {
      try {threads[id-1]=std::thread([this,id] {worker(id);});++capacity;}
      catch (...) {break;} // Startup allocation/thread failure leaves a usable smaller executor.
    }
  }
  ~Impl() {
    {std::lock_guard lock(mutex);stopping=true;}
    ready.notify_all();
    for (auto& thread:threads) if (thread.joinable()) thread.join();
  }
  void consume(unsigned id) noexcept {
    try {
      // Compare/exchange avoids wrapping the counter even for SIZE_MAX work.
      size_t first=next.load(std::memory_order_relaxed);
      while (first<count) {
        const size_t end=first+std::min(grain,count-first);
        if (next.compare_exchange_weak(first,end,std::memory_order_relaxed)) {
          work(first,end,id);first=next.load(std::memory_order_relaxed);
        }
      }
    } catch (...) {errors[id]=std::current_exception();}
  }
  void worker(unsigned id) {
    size_t observed=0;
    std::unique_lock lock(mutex);
    for (;;) {
      ready.wait(lock,[&] {return stopping || epoch!=observed;});
      if (stopping) return;
      observed=epoch;
      if (id>=participants) continue;
      lock.unlock();consume(id);lock.lock();
      if (--pending==0) finished.notify_one();
    }
  }
  unsigned run(size_t size,size_t chunk,unsigned requested,const Work& callback) {
    {
      std::lock_guard lock(mutex);
      work=callback;count=size;grain=chunk;next=0;errors={};
      participants=std::min({capacity,requested,unsigned(std::min(size/chunk+(size%chunk!=0),size_t(4)))});
      pending=participants-1;++epoch;
    }
    ready.notify_all();consume(0);
    {
      std::unique_lock lock(mutex);finished.wait(lock,[&] {return pending==0;});
      work={}; // Release captures before reporting success or failure.
    }
    for (const auto& error:errors) if (error) std::rethrow_exception(error);
    return participants;
  }
};
ParallelRanges::ParallelRanges()=default;
ParallelRanges::~ParallelRanges()=default;
unsigned ParallelRanges::run(size_t count,size_t grain,unsigned maximum,const Work& work) {
  if (!grain || !maximum || !work) throw std::invalid_argument("Invalid parallel range work");
  if (!count) return 0;
  maximum=std::min(maximum,4u);
  if (maximum==1 || count<=grain) {work(0,count,0);return 1;}
  if (!impl_) impl_=std::make_unique<Impl>(4);
  return impl_->run(count,grain,maximum,work);
}
} // namespace ovr::detail
