// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "packed_pose_transforms.h"
#include <functional>
#include <memory>
#include <optional>
#include <ovr/immutable_bytes.h>
#include <ovr/instance_transform_source.h>

namespace ovr::detail {
// Queue-ordered raw source tables and independently retained worlds/classes in
// three frame slots. Calls are serialized; a slot must be retired before prepare.
class PackedInstanceUploads {
public:
  using Range=InstanceTransformSource::ParentRange;
  struct Allocation {
    std::shared_ptr<void> owner;
    VkDescriptorBufferInfo buffer{};
    void* mapped{};
  };
  using Allocate=std::function<Allocation(VkDeviceSize,VkBufferUsageFlags,bool)>;
  struct TransferSource {
    std::shared_ptr<const void> lease;
    VkBuffer buffer{};
    VkDeviceSize offset{},size{};
  };
  // An allocator-owned, sealed host payload on this device. The result must
  // name exactly the immutable slice, be ready for transfer reads at submit,
  // and not alias uploader allocations. Missing/incompatible backing stages
  // normally. The lease owns the buffer and its device lifetime.
  using Resolve=std::function<std::optional<TransferSource>(const ImmutableBytes&)>;
  // Immutable submission status ownership. Read only after the corresponding
  // fence/timeline completes. A retained output may keep this value after the
  // frame slot is reused; its allocation is never overwritten while held.
  class Completion {
  public:
    using Diagnostics=PackedPoseTransforms::Diagnostics;
    explicit operator bool() const noexcept { return bool(owner_); }
    Diagnostics diagnostics() const noexcept;
    // Numeric rejection is expected only for raw sources. Descriptor/binding
    // failures are always fatal, attributed to this submission's serial.
    void validate(uint64_t serial) const;
  private:
    friend class PackedInstanceUploads;
    std::shared_ptr<const void> owner_;
    const void* mapped_{};
    bool raw_{};
  };
  static bool supported(VkPhysicalDevice);
  PackedInstanceUploads(VkPhysicalDevice,VkDevice,Allocate,VkPipelineCache=VK_NULL_HANDLE,Resolve={});
  ~PackedInstanceUploads(); // all submissions must be retired first
  PackedInstanceUploads(const PackedInstanceUploads&)=delete;
  PackedInstanceUploads& operator=(const PackedInstanceUploads&)=delete;

  // Conservative eligibility, before any output is GPU-owned. No allocations
  // by this uploader, no placement scans or CPU local/world constructions.
  // Source synchronization may recover its mapping if its history has expired.
  bool canPrepare(const InstanceTransformSource&,std::span<const Range>) const noexcept;
  // Admission excludes CPU-owned holes (e.g. transparent instances). World and
  // class descriptors address the complete global instance table, including its
  // ordinary prefix. Only admitted rows may consume the returned class values.
  void prepare(unsigned retiredSlot,const InstanceTransformSource&,
               std::span<const Range>,VkDescriptorBufferInfo worlds,uint64_t worldGeneration);
  bool record(VkCommandBuffer,unsigned slot);
  void submitted(unsigned slot) noexcept;
  // After successfully waiting this slot's submission fence, release only
  // direct transfer-source leases. CPU payload owners remain independent;
  // worlds, table provenance, admission and completion receipts stay intact.
  // Idempotent. A prepared/unsubmitted slot is refused without releasing it.
  void retireUploadSources(unsigned slot);
  // Discard the unsubmitted command buffer first. Failed/aborted preparations
  // publish no provenance; retry reinitializes uncertain shared tables.
  void abort(unsigned slot) noexcept;
  void invalidateWorlds(unsigned slot) noexcept;
  VkDescriptorBufferInfo flags(unsigned slot) const;
  std::span<const Range> admitted(unsigned slot) const;
  std::span<const PackedPoseTransforms::Range> work(unsigned slot) const;
  size_t preparedRows(unsigned slot) const;
  VkDeviceSize uploadedBytes(unsigned slot) const;
  VkDeviceSize stagedBytes(unsigned slot) const;
  size_t metadataVisits(unsigned slot) const;
  uint32_t failure(unsigned slot) const; // diagnostic only, after slot fence
  Completion completion(unsigned slot) const; // after record; empty for no work
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
