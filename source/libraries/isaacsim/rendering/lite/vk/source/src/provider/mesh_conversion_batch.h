// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "mesh_conversion.h"
#include "core/parallel_ranges.h"
#include <algorithm>
#include <stdexcept>
#include <utility>

namespace ovr::provider {
// Synchronous batch lifetime: inputs must remain immutable until return, even
// if consume throws. Results reach consume in input order on the calling thread.
// Bounds queued logical output, not total allocator/scratch/input memory. A job
// larger than the queue budget runs alone on the caller instead of being queued.
// One caller at a time; callbacks must not reenter this executor. Up to four
// participants include the calling thread. The caller owns deduplication and
// transactional scene publication.
class MeshConversionBatch {
public:
    template<class Consume>
    void run(std::span<const MeshConversionInput> inputs,
             MeshConversionSettings settings, size_t workers,
             size_t queued_output_bytes, Consume&& consume) {
        if (!workers) throw std::invalid_argument("Mesh conversion needs at least one worker");
        workers = std::min(workers, size_t(4));
        size_t begin = 0;
        while (begin < inputs.size()) {
            const auto first = mesh_conversion_size(inputs[begin]);
            if (workers == 1 || first.maximum_output_bytes > queued_output_bytes || !queued_output_bytes) {
                consume(begin, convert_mesh(inputs[begin], settings));
                ++begin;
                continue;
            }
            size_t end = begin, bytes = 0;
            while (end < inputs.size() && end - begin < workers) {
                const auto size = mesh_conversion_size(inputs[end]);
                if (size.maximum_output_bytes > queued_output_bytes - bytes) break;
                bytes += size.maximum_output_bytes;
                ++end;
            }
            if (end == begin + 1) {
                consume(begin, convert_mesh(inputs[begin], settings));
                begin = end;
                continue;
            }
            // Reuse the collection's workers across windows. The executor joins
            // every task before returning or throwing; callbacks publish in order
            // on this caller only after conversion has completed.
            std::vector<MeshConversionResult> results(end - begin);
            executor_.run(results.size(), 1, static_cast<unsigned>(workers),
                [&](size_t first, size_t last, unsigned) {
                    for (size_t index = first; index < last; ++index)
                        results[index] = convert_mesh(inputs[begin + index], settings);
                });
            for (size_t index = begin; index < end; ++index)
                consume(index, std::move(results[index - begin]));
            begin = end;
        }
    }
private:
    ovr::detail::ParallelRanges executor_;
};
} // namespace ovr::provider
