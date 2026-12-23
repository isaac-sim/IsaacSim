// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <ovr/instance_view.h>
#include <memory>
#include <span>
#include <ovr/scene.h>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// A digest of index data streamed in any number of spans (upload chunks): the same indices give
// the same value however they are split. Four lanes of 64-bit words over the stream; each word's
// step is a bijection of its lane, so a change confined to one word always changes the digest.
// Changes in several words can be constructed to collide (they do not by chance in practice); a
// collision makes the refit an invalid update. Comparing against the previous upload's indices
// exactly is the option if a guarantee is needed.
class IndexDigest {
public:
  void add(std::span<const uint32_t> indices);
  uint64_t value() const;

private:
  void block(const uint32_t *indices);
  std::array<uint64_t, 4> lanes_{1, 2, 3, 4};
  std::array<uint32_t, 8> pending_{};
  uint32_t pendingCount_{};
  uint64_t count_{};
};
// Optional Vulkan visibility-query geometry. No stage/application input
// beyond the renderer's ordinary mesh upload, draws and instances is required.
// prepare() requires a retired frame slot; record() adds builds to its command
// buffer. reset() requires all frames retired (the existing upload boundary).
class RayScene {
public:
  RayScene(VkPhysicalDevice, VkDevice, uint32_t frameCount);
  ~RayScene();
  RayScene(const RayScene &) = delete;
  RayScene &operator=(const RayScene &) = delete;
  VkDescriptorSetLayout layout() const;
  void reset();
  // Refits are on (OVR_RAY_REFIT): report each upload's index digest (uploaded).
  bool refits() const;
  // The vertex and index buffers now hold an upload whose indices have this digest (IndexDigest).
  // A re-upload refits the previous structures only when its draw ranges, vertex count and index
  // digest are the same: an update build requires the indices its source was built with.
  void uploaded(uint64_t indexDigest);
  void prepare(uint32_t slot, VkBuffer vertices, VkBuffer indices,
               uint32_t vertexCount, uint32_t indexCount, bool splitVertices,
               std::span<const Draw>, InstanceView,
               const std::array<float, 4> &origin,
               std::span<const uint32_t> commonKinds = {},
               std::span<const uint8_t> materialBlending = {},
               std::span<const uint8_t> materialCoverage = {});
  // GI connection traversal (OVR_GI_RAY_QUERY). Instance custom index = the
  // renderer instance; shader binding table offset = range << 4 | the
  // software scene's object flags (cull, clockwise, common, blended);
  // materials hold one record per range (its first index). No culling or
  // forced opacity: the GI shader confirms each candidate with the software
  // triangle and coverage tests. Degenerate instances are skipped. Common
  // material records stay available (this mode reads no material table).
  void setGiTraversal(bool enabled);
  bool giTraversal() const;
  // New vertex or index data in the same buffers: the next prepare rebuilds the bottom-level
  // structures (frames in flight keep the ones they recorded).
  void invalidateGeometry();
  void prepare(uint32_t slot, VkBuffer vertices, VkBuffer indices,
               uint32_t vertexCount, uint32_t indexCount, bool splitVertices,
               std::span<const Draw> draws, std::span<const Instance> instances,
               const std::array<float, 4> &origin) {
    prepare(slot, vertices, indices, vertexCount, indexCount, splitVertices,
            draws, InstanceView(instances), origin);
  }
  void record(VkCommandBuffer, uint32_t slot);
  // Publish queue ordering only after vkQueueSubmit succeeds. A recording
  // failure must not make an unbuilt BLAS appear ready on a later attempt.
  void submitted(uint32_t slot);
  VkDescriptorSet descriptors(uint32_t slot) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl;
};
} // namespace ovr::detail
