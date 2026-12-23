// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstddef>
#include <functional>
#include <memory>

namespace ovr::detail {
// Owned, synchronous range execution. One caller at a time; callbacks must not
// reenter this executor. At most four participants including the calling thread.
// Every callback has finished before run returns or rethrows a worker exception.
// Thread-local state (including FP controls) is not propagated between jobs;
// callbacks that depend on it must establish their own execution environment.
class ParallelRanges {
public:
  using Work=std::function<void(size_t begin,size_t end,unsigned participant)>;
  ParallelRanges();
  ~ParallelRanges();
  ParallelRanges(const ParallelRanges&)=delete;
  ParallelRanges& operator=(const ParallelRanges&)=delete;
  // Participant indices are in [0, returned count). Zero work launches no
  // callbacks. maxParticipants=1 uses only the caller; grain must be positive.
  unsigned run(size_t count,size_t grain,unsigned maxParticipants,const Work&);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
