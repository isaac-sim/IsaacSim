// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "lod_cache.h"
#include <condition_variable>
#include <list>
#include <mutex>
#include <ovr/geometry_boundaries.h>
#include <ovr/geometry_lod_queue.h>
#include <stdexcept>
#include <thread>
#include <iterator>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace ovr::geometry {
struct LodQueue::Impl {
  struct Job {
    Request request;
    Completion completion;
    std::stop_token stop;
    size_t sourceBytes{}, resultBytes{};
    const GeometryStorage *sourceIdentity{};
  };
  explicit Impl(Limits value) : limits(value) {
    if (!limits.jobs || !limits.sourceBytes || !limits.resultBytes || !limits.workers)
      throw std::invalid_argument("LOD queue limits must be positive");
    state.generation = 1;
    try {
      for (size_t i = 0; i < limits.workers; ++i)
        threads.emplace_back([this] { run(); });
    } catch (...) {
      stop();
      throw;
    }
  }
  void stop() {
    {
      std::lock_guard lock(mutex);
      stopping = true;
      cancel.request_stop();
    }
    changed.notify_all();
    for (auto &thread : threads) thread.join();
    threads.clear();
  }
  ~Impl() { stop(); }
  // Jobs over one draw range each share their chunk's source storage. Charge
  // that storage once while any admitted job still holds it, so a chunk with
  // many ranges does not exhaust the budget (and admission) by repetition.
  void chargeSource(const GeometryStorage *identity, size_t bytes) {
    if (++sourceUsers[identity] == 1)
      state.sourceBytes += bytes;
  }
  void releaseSource(const Job &job) {
    const auto found = sourceUsers.find(job.sourceIdentity);
    if (found == sourceUsers.end())
      return;
    if (--found->second == 0) {
      sourceUsers.erase(found);
      state.sourceBytes -= job.sourceBytes;
    }
  }
  void release(const Job &job, bool source) {
    --state.jobs;
    state.reservedResultBytes -= job.resultBytes;
    if (source)
      releaseSource(job);
  }
  void run() {
    std::unique_lock lock(mutex);
    for (;;) {
      changed.wait(lock, [&] { return stopping || !pending.empty(); });
      if (stopping)
        return;
      // Splice nodes allocated by admission; completion publication cannot fail
      // due to another queue allocation after an expensive preparation
      // succeeds.
      active.splice(active.end(), pending, pending.begin());
      const auto current = std::prev(active.end());
      ++runningJobs;
      state.running = true;
      auto &job = *current;
      lock.unlock();
      try {
        const auto &source = *job.request.source;
        auto indices =
            std::span(source.indices)
                .subspan(job.request.firstIndex, job.request.indexCount);
        std::vector<uint32_t> local;
        local.reserve(indices.size());
        for (size_t i = 0; i < indices.size() && !job.stop.stop_requested();
             ++i) {
          const auto index = indices[i];
          if (index < job.request.vertexBase ||
              uint64_t(index) - job.request.vertexBase >=
                  source.vertices.size())
            throw std::invalid_argument(
                "LOD queue range references another geometry chunk");
          local.push_back(index - job.request.vertexBase);
        }
        if (!job.stop.stop_requested()) {
          if (job.request.coverage) {
            job.completion.coverage=prepareCoverageHierarchy(source.vertices,local,*job.request.coverage,job.stop);
            if(job.completion.coverage)
              for(auto& index:job.completion.coverage->indices)index+=job.request.vertexBase;
          } else if (job.request.regional) {
            auto options = *job.request.regional;
            std::optional<std::vector<uint8_t>> peerLocks;
            if (options.policy == RegionalLodPolicy::Contour &&
                source.boundaryOwnershipKnown &&
                (job.request.firstIndex ||
                 job.request.indexCount != source.indices.size())) {
              // Admission accounts for the source mask. A derived peer mask
              // can be larger when the owner has no external constraints.
              const size_t remaining = options.inputBytes -
                                       source.vertices.size() * sizeof(Vertex) -
                                       local.size() * sizeof(uint32_t);
              if (source.vertices.size() <= remaining)
                peerLocks = rangeBoundaryLocks(
                    source.vertices, source.indices, job.request.firstIndex,
                    job.request.indexCount, job.request.vertexBase,
                    options.contour.scratchBytes, job.stop);
              if (!peerLocks)
                options.policy = RegionalLodPolicy::Surface;
              else
                for (size_t i = 0; i < source.boundaryLocks.size(); ++i)
                  (*peerLocks)[i] |= source.boundaryLocks[i];
            }
            job.completion.regional = prepareRegionalLod(
                source.vertices, local, options, job.stop,
                {source.boundaryOwnershipKnown,
                 peerLocks ? std::span<const uint8_t>(*peerLocks)
                           : std::span<const uint8_t>(source.boundaryLocks)});
          } else {
            // Whole-range LOD is deterministic in its referenced inputs; a
            // persistent content-addressed entry skips simplification and
            // clustering on relaunch or for repeated content.
            auto *cache = detail::LodCache::instance();
            std::optional<detail::LodCacheKey> cacheKey;
            bool cached = false;
            if (cache) {
              cacheKey = detail::LodCache::key(source.vertices, local, job.request.options);
              if (auto entry = cache->load(*cacheKey, source.vertices.size(), local.size())) {
                job.completion.lod = std::move(entry->lod);
                job.completion.hierarchy = std::move(entry->hierarchy);
                cached = true;
              }
            }
            if (!cached)
              job.completion.lod = prepareLod(source.vertices, local,
                                              job.request.options, job.stop);
            if (job.completion.lod && !cached && !job.stop.stop_requested()) {
              // A chain's hierarchy covers its coarsest level; finer levels
              // are drawn whole.
              const auto &lod = *job.completion.lod;
              const std::span<const uint32_t> covered =
                  lod.levels.empty() ? std::span<const uint32_t>(lod.indices)
                                     : std::span<const uint32_t>(lod.indices).subspan(
                                           lod.levels.back().first, lod.levels.back().count);
              const auto clusters = cluster(source.vertices, covered);
              job.completion.hierarchy = hierarchy(clusters.meshlets);
            }
            // Cancellation also returns no LOD; only completed work is stored.
            if (cacheKey && !cached && !job.stop.stop_requested())
              cache->store(*cacheKey, local.size(),
                           {job.completion.lod, job.completion.hierarchy});
            if (job.completion.lod && !job.stop.stop_requested())
              for (auto &index : job.completion.lod->indices)
                index += job.request.vertexBase;
          }
        }
      } catch (...) {
        job.completion.error = std::current_exception();
      }
      // Release original geometry before publishing bounded derived data.
      // Uncharge while this job still holds it, so the storage address
      // cannot be reused by a new admission while still counted.
      auto held = std::move(job.request.source);
      lock.lock();
      releaseSource(job);
      lock.unlock();
      held.reset();
      lock.lock();
      state.running = --runningJobs != 0;
      if (stopping || job.completion.generation != state.generation) {
        release(job, false);
        active.erase(current);
      } else {
        ready.splice(ready.end(), active, current);
        state.ready = ready.size();
      }
    }
  }
  Limits limits;
  mutable std::mutex mutex;
  std::condition_variable changed;
  Status state;
  bool stopping{};
  std::stop_source cancel;
  std::list<Job> pending, active, ready;
  std::unordered_set<uint64_t> keys;
  std::unordered_map<const GeometryStorage *, size_t> sourceUsers;
  size_t runningJobs{};
  std::vector<std::thread> threads;
};

LodQueue::LodQueue() : LodQueue(Limits{}) {}
LodQueue::LodQueue(Limits limits) : impl_(std::make_unique<Impl>(limits)) {}
LodQueue::~LodQueue() = default;
uint64_t LodQueue::reset() {
  std::stop_source next;
  auto &p = *impl_;
  std::lock_guard lock(p.mutex);
  if (p.state.generation == UINT64_MAX)
    throw std::overflow_error("LOD generation exhausted");
  p.cancel.request_stop();
  p.cancel = std::move(next);
  for (const auto &job : p.pending)
    p.release(job, true);
  for (const auto &job : p.ready)
    p.release(job, false);
  p.pending.clear();
  p.ready.clear();
  p.keys.clear();
  p.state.ready = 0;
  return ++p.state.generation;
}
LodQueue::Admission LodQueue::enqueue(Request request) {
  auto &p = *impl_;
  if (!request.source || request.indexCount % 3 ||
      request.firstIndex > request.source->indices.size() ||
      request.indexCount >
          request.source->indices.size() - request.firstIndex ||
      request.source->vertices.size() >
          uint64_t(UINT32_MAX) - request.vertexBase ||
      (!request.source->boundaryLocks.empty() &&
       (!request.source->boundaryOwnershipKnown ||
        request.source->boundaryLocks.size() != request.source->vertices.size())))
    throw std::invalid_argument("Invalid LOD queue geometry range");
  if (request.regional &&
      (!request.regional->inputBytes || !request.regional->outputBytes))
    throw std::invalid_argument("Regional LOD queue limits must be positive");
  if(request.coverage && (request.regional || !request.coverage->inputBytes ||
      !request.coverage->outputBytes || !request.coverage->scratchBytes))
    throw std::invalid_argument("Invalid coverage hierarchy queue options");
  const bool derived=bool(request.regional || request.coverage);
  const size_t nodeBytes =
      derived
          ? 0
          : hierarchyNodeCapacity(request.indexCount) * sizeof(HierarchyNode);
  // Charge retained allocation capacities, not just the used spans. Scratch
  // inside meshoptimizer is additional, bounded indirectly by admitted input.
  const auto &v = request.source->vertices;
  const auto &i = request.source->indices;
  if (v.capacity() > p.limits.sourceBytes / sizeof(Vertex) ||
      i.capacity() > (p.limits.sourceBytes - v.capacity() * sizeof(Vertex)) /
                         sizeof(uint32_t) ||
      nodeBytes > p.limits.resultBytes ||
      (!derived &&
       request.indexCount >
           (p.limits.resultBytes - nodeBytes) / sizeof(uint32_t)))
    return Admission::TooLarge;
  size_t sourceBytes =
      v.capacity() * sizeof(Vertex) + i.capacity() * sizeof(uint32_t);
  if (request.source->boundaryLocks.capacity() > p.limits.sourceBytes - sourceBytes)
    return Admission::TooLarge;
  sourceBytes += request.source->boundaryLocks.capacity();
  if (request.regional &&
      (request.regional->outputBytes > p.limits.resultBytes ||
       v.size() > request.regional->inputBytes / sizeof(Vertex) ||
       request.indexCount >
           (request.regional->inputBytes - v.size() * sizeof(Vertex)) /
               sizeof(uint32_t)))
    return Admission::TooLarge;
  if (request.regional && request.source->boundaryLocks.size() >
      request.regional->inputBytes - v.size() * sizeof(Vertex) - size_t(request.indexCount) * sizeof(uint32_t))
    return Admission::TooLarge;
  if(request.coverage && (request.coverage->outputBytes>p.limits.resultBytes ||
      v.size()>request.coverage->inputBytes/sizeof(Vertex) ||
      request.indexCount>(request.coverage->inputBytes-v.size()*sizeof(Vertex))/sizeof(uint32_t)))
    return Admission::TooLarge;
  const size_t resultBytes =
      request.regional
          ? request.regional->outputBytes
          : request.coverage ? request.coverage->outputBytes
          : size_t(request.indexCount) * sizeof(uint32_t) + nodeBytes;
  {
    std::lock_guard lock(p.mutex);
    if (request.generation != p.state.generation)
      return Admission::Stale;
    if (p.keys.contains(request.key))
      return Admission::Duplicate;
    const bool sharedSource = p.sourceUsers.contains(request.source.get());
    if (p.state.jobs >= p.limits.jobs ||
        (!sharedSource && sourceBytes > p.limits.sourceBytes - p.state.sourceBytes) ||
        resultBytes > p.limits.resultBytes - p.state.reservedResultBytes)
      return Admission::Full;
    const uint64_t key = request.key;
    const auto *identity = request.source.get();
    p.keys.insert(key);
    try {
      p.sourceUsers.reserve(p.sourceUsers.size() + 1);
      p.pending.push_back({std::move(request),
                           {p.state.generation, key, {}, {}},
                           p.cancel.get_token(),
                           sourceBytes,
                           resultBytes,
                           identity});
    } catch (...) {
      p.keys.erase(key);
      throw;
    }
    ++p.state.jobs;
    p.chargeSource(identity, sourceBytes);
    p.state.reservedResultBytes += resultBytes;
  }
  p.changed.notify_one();
  return Admission::Queued;
}
std::optional<LodQueue::Completion> LodQueue::take() {
  auto &p = *impl_;
  std::lock_guard lock(p.mutex);
  if (p.ready.empty())
    return std::nullopt;
  auto &job = p.ready.front();
  p.release(job, false);
  p.keys.erase(job.completion.key);
  auto completion = std::move(job.completion);
  p.ready.pop_front();
  p.state.ready = p.ready.size();
  return completion;
}
LodQueue::Status LodQueue::status() const {
  auto &p = *impl_;
  std::lock_guard lock(p.mutex);
  return p.state;
}
} // namespace ovr::geometry
