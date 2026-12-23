// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstddef>
#include <ovr/retained_records.h>
#include <ovr/scene.h>
#include <ovr/instance_view.h>

namespace ovr::detail {
inline constexpr RetainedRecords<Instance>::Bytes instanceTransformBytes{
    offsetof(Instance, transform), sizeof(Instance::transform)};
inline constexpr RetainedRecords<Instance>::Bytes instanceMaterialBytes{
    offsetof(Instance, tint), sizeof(Instance) - offsetof(Instance, tint)};
static_assert(instanceTransformBytes.offset == 0 &&
              instanceTransformBytes.size == instanceMaterialBytes.offset);
inline constexpr RetainedRecords<Instance>::Bytes instanceTranslationBytes{
    offsetof(Instance, transform) + 12*sizeof(float), 3*sizeof(float)};
inline constexpr std::array<RetainedRecords<Instance>::Bytes,2> instanceClassBytes{{
    {0, instanceTranslationBytes.offset},
    {instanceTranslationBytes.offset + instanceTranslationBytes.size,
     sizeof(Instance) - instanceTranslationBytes.offset - instanceTranslationBytes.size}}};

// Publish position-only changes without invalidating linear-transform or
// material dependencies. Bit comparison preserves signed zeros/NaNs; the draw
// classifier separately tracks point collapses whose status depends on finite
// translation. No application-authored change hint is involved.
inline bool updateInstanceTransform(RetainedRecords<Instance>& records, size_t index,
                                    const std::array<float,16>& transform) {
  const auto& prior = records.at(index).transform;
  if (std::memcmp(prior.data(), transform.data(), 12*sizeof(float)) == 0 &&
      std::memcmp(&prior[15], &transform[15], sizeof(float)) == 0)
    return records.updateElements(index, &Instance::transform, 12,
                                   std::span<const float>(transform.data()+12,3));
  return records.updateField(index, &Instance::transform, transform);
}
inline bool updateInstanceTransform(RetainedRecords<InstanceTransform>& records, size_t index,
                                    const std::array<float,16>& transform) {
  const auto& prior = records.at(index).matrix;
  if (std::memcmp(prior.data(), transform.data(), 12*sizeof(float)) == 0 &&
      std::memcmp(&prior[15], &transform[15], sizeof(float)) == 0)
    return records.updateElements(index, &InstanceTransform::matrix, 12,
                                   std::span<const float>(transform.data()+12,3));
  return records.updateField(index, &InstanceTransform::matrix, transform);
}
inline bool updateInstanceTransform(InstanceTransformSource& source, size_t index,
                                    const std::array<float,16>& transform) {
  // Only the ordinary prefix is writable. Reading it directly avoids resolving
  // unrelated factor state during mesh/direct-provider publication.
  const auto& prior = source.ordinary().at(index).matrix;
  if (std::memcmp(prior.data(), transform.data(), 12*sizeof(float)) == 0 &&
      std::memcmp(&prior[15], &transform[15], sizeof(float)) == 0)
    return source.updateElements(index,12,std::span<const float>(transform.data()+12,3));
  return source.update(index,{transform});
}
} // namespace ovr::detail
