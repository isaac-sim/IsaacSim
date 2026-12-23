// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "ray_scene.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <compare>
#include <cstdio>
#include <cstring>
#include <limits>
#include <span>
#include <stdexcept>
#include <vector>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Ray scene Vulkan error " +
                             std::to_string(result));
}
VkDeviceSize aligned(VkDeviceSize size, VkDeviceSize alignment) {
  return (size + alignment - 1) & ~(alignment - 1);
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 source,
             VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 destination,
             VkAccessFlags2 destinationAccess) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = source;
  memory.srcAccessMask = sourceAccess;
  memory.dstStageMask = destination;
  memory.dstAccessMask = destinationAccess;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(cmd, &dependency);
}
struct Range {
  uint32_t first{}, count{};
  auto operator<=>(const Range &) const = default;
};
struct Material {
  uint32_t firstIndex{}, uvBase{}, uvStride{}, texture{};
  float opacity{}, threshold{}, alpha{}, channel{};
};
static_assert(sizeof(Material) == 32);
constexpr uint64_t digestMultiplier = 0x9e3779b97f4a7c15ull;
void digestStep(uint64_t &lane, uint64_t word) {
  lane = std::rotl((lane ^ word) * digestMultiplier, 29);
}
} // namespace

void IndexDigest::block(const uint32_t *indices) {
  for (unsigned lane = 0; lane < 4; ++lane) {
    uint64_t word;
    std::memcpy(&word, indices + 2 * lane, 8);
    digestStep(lanes_[lane], word);
  }
}
void IndexDigest::add(std::span<const uint32_t> indices) {
  count_ += indices.size();
  // Complete a block left over from the previous span, so blocks follow the whole stream.
  while (pendingCount_ && !indices.empty()) {
    pending_[pendingCount_++] = indices.front();
    indices = indices.subspan(1);
    if (pendingCount_ == pending_.size()) {
      block(pending_.data());
      pendingCount_ = 0;
    }
  }
  size_t at = 0;
  for (; at + 8 <= indices.size(); at += 8) block(indices.data() + at);
  for (; at < indices.size(); ++at) pending_[pendingCount_++] = indices[at];
}
uint64_t IndexDigest::value() const {
  // The stream's last partial block, then its length.
  auto lanes = lanes_;
  for (uint32_t i = 0; i < pendingCount_; ++i) digestStep(lanes[i % 4], pending_[i]);
  uint64_t digest = count_;
  for (const auto lane : lanes) digestStep(digest, lane);
  return digest;
}

struct RayScene::Impl {
  VkDevice device{};
  VkPhysicalDeviceMemoryProperties memory{};
  VkPhysicalDeviceAccelerationStructurePropertiesKHR limits{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR};
  PFN_vkCreateAccelerationStructureKHR create{};
  PFN_vkDestroyAccelerationStructureKHR destroy{};
  PFN_vkGetAccelerationStructureBuildSizesKHR sizes{};
  PFN_vkGetAccelerationStructureDeviceAddressKHR address{};
  PFN_vkCmdBuildAccelerationStructuresKHR build{};
  PFN_vkCmdWriteAccelerationStructuresPropertiesKHR writeProperties{};
  PFN_vkCmdCopyAccelerationStructureKHR copy{};
  struct Buffer {
    VkDevice device{};
    VkBuffer handle{};
    VkDeviceMemory memory{};
    VkDeviceSize size{};
    void *mapped{};
    ~Buffer() {
      if (mapped)
        vkUnmapMemory(device, memory);
      if (handle)
        vkDestroyBuffer(device, handle, nullptr);
      if (memory)
        vkFreeMemory(device, memory, nullptr);
    }
    VkDeviceAddress address() const {
      VkBufferDeviceAddressInfo info{
          VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO};
      info.buffer = handle;
      return vkGetBufferDeviceAddress(device, &info);
    }
  };
  struct Geometry {
    Impl *owner{};
    std::vector<Range> ranges;
    // The buffers the structures were built from: a reallocated vertex or index buffer (same
    // ranges, new address or vertex count) must rebuild them, or rays traverse freed memory.
    VkDeviceAddress vertices{}, indices{};
    uint32_t vertexCount{};
    bool split{};
    // The uploaded index data's digest: an update build requires the indices its source was built
    // with, so a refit requires the same digest.
    uint64_t indexDigest{};
    std::vector<VkAccelerationStructureKHR> handles;
    // Each handle's device address, queried once: one query per draw every frame was most of
    // prepare()'s CPU.
    std::vector<VkDeviceAddress> addresses;
    std::vector<VkAccelerationStructureGeometryKHR> descriptions;
    // Each structure's build scratch bytes (aligned) and the first structure of each batch built
    // together: one build command per batch, whose scratch regions fit the scratch buffer.
    std::vector<VkDeviceSize> scratchOffsets;
    std::vector<size_t> batches;
    std::unique_ptr<Buffer> storage, scratch;
    // Compacted sizes, written after the build (OVR_RAY_COMPACTION, on by default).
    VkQueryPool compactedSizes{};
    // A compacted copy: the built structures it copies from, kept until the frame slot that
    // recorded the copy (copySlot) is prepared again, by which time that submission has completed.
    std::shared_ptr<Geometry> source;
    uint32_t copySlot{~0u};
    // The frame slot that recorded the build: its sizes are read once that slot is prepared again.
    uint32_t buildSlot{~0u};
    // A refit (OVR_RAY_REFIT): the previous upload's structures, which this one's build updates
    // from (the same ranges, vertex count and indices, new vertex data), kept until the slot that
    // recorded the update is prepared again.
    std::shared_ptr<Geometry> refitSource;
    // Built to allow updates: only geometry that has been re-uploaded with the same layout before
    // (ALLOW_UPDATE doubled the robot demo warehouse's compacted structures, 0.76 -> 1.50 GB).
    bool updatable{};
    bool compactionRead{};
    bool recorded{};
    ~Geometry() {
      for (auto handle : handles)
        owner->destroy(owner->device, handle, nullptr);
      if (compactedSizes) vkDestroyQueryPool(owner->device, compactedSizes, nullptr);
    }
  };
  struct Slot {
    Impl *owner{};
    VkDescriptorSet descriptors{};
    std::shared_ptr<Geometry> geometry;
    std::unique_ptr<Buffer> storage, scratch, instances, materials;
    VkAccelerationStructureKHR handle{};
    uint32_t count{};
    // What this slot's instance records were written for (change ranges): the geometry, draws (by
    // serial), origin, buffers and instance version. recordOf: per instance, its record index + 1
    // (0: none).
    const Geometry *recordGeometry{};
    uint64_t recordDraws{};
    std::array<float, 4> recordOrigin{};
    VkBuffer recordVertices{}, recordIndices{};
    uint32_t recordVertexCount{};
    bool recordSplit{}, recordGi{}, versioned{};
    InstanceView::Version version{};
    std::vector<uint32_t> recordOf;
    // Whether the records changed since this slot's top-level structure was last built, and whether
    // that build was submitted (a failed submission leaves the structure to build again).
    bool dirty{true}, built{};
    size_t materialBytes{sizeof(Material)};
    ~Slot() {
      if (handle)
        owner->destroy(owner->device, handle, nullptr);
    }
  };
  VkDescriptorSetLayout layout{};
  VkDescriptorPool pool{};
  bool giTraversal{};
  std::shared_ptr<Geometry> geometry;
  // The structures of the last upload's geometry, kept across a re-upload for a refit (reset,
  // invalidateGeometry).
  std::shared_ptr<Geometry> retained;
  // The index digest of the upload the vertex and index buffers hold (uploaded).
  uint64_t uploadedIndices{};
  // Re-uploaded geometry with the same draw ranges, vertex count and indices (a deforming mesh:
  // Lite re-uploads the scene) updates the previous structures from the new vertices instead of
  // building them, from the second such upload on (the first builds them to allow it), unless
  // OVR_RAY_REFIT=0.
  const bool refit = [] {
    const char *value = std::getenv("OVR_RAY_REFIT");
    return !value || std::strcmp(value, "0") != 0;
  }();
  // The latest draws (their index ranges, instances and facing), their sorted unique ranges, each
  // draw's range index, each instance's draw (~0u: none) and a serial that changes with them;
  // sorting every frame's draws cost the robot demo warehouse 0.8 ms of CPU.
  struct DrawKey {
    uint32_t firstIndex, indexCount, firstInstance, instanceCount;
    bool cullBackFaces, frontFaceClockwise;
    bool operator==(const DrawKey &) const = default;
  };
  std::vector<DrawKey> drawKeys;
  std::vector<Range> drawRanges;
  std::vector<uint32_t> drawRange, instanceDraw;
  bool sharedInstances{};
  uint64_t drawSerial{};
  bool skippedInstanceReported{};
  std::unique_ptr<Buffer> emptyGeometry;
  std::vector<std::unique_ptr<Slot>> slots;

  ~Impl() {
    slots.clear();
    geometry.reset();
    if (pool)
      vkDestroyDescriptorPool(device, pool, nullptr);
    if (layout)
      vkDestroyDescriptorSetLayout(device, layout, nullptr);
  }
  std::unique_ptr<Buffer> buffer(VkDeviceSize bytes, VkBufferUsageFlags usage,
                                 bool host = false) {
    auto result = std::make_unique<Buffer>();
    result->device = device;
    result->size = std::max<VkDeviceSize>(bytes, 16);
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = result->size;
    info.usage = usage | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
    check(vkCreateBuffer(device, &info, nullptr, &result->handle));
    VkMemoryRequirements required;
    vkGetBufferMemoryRequirements(device, result->handle, &required);
    const auto properties = host ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                       VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                                 : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = 0;
    while (
        type < memory.memoryTypeCount &&
        (!(required.memoryTypeBits & (1u << type)) ||
         (memory.memoryTypes[type].propertyFlags & properties) != properties))
      ++type;
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("Ray scene memory type unavailable");
    VkMemoryAllocateFlagsInfo flags{
        VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO};
    flags.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.pNext = &flags;
    allocation.allocationSize = required.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device, &allocation, nullptr, &result->memory));
    check(vkBindBufferMemory(device, result->handle, result->memory, 0));
    if (host)
      check(vkMapMemory(device, result->memory, 0, VK_WHOLE_SIZE, 0,
                        &result->mapped));
    return result;
  }
  VkAccelerationStructureKHR structure(VkAccelerationStructureTypeKHR type,
                                       const Buffer &storage,
                                       VkDeviceSize offset, VkDeviceSize size) {
    VkAccelerationStructureCreateInfoKHR info{
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
    info.type = type;
    info.buffer = storage.handle;
    info.offset = offset;
    info.size = size;
    VkAccelerationStructureKHR result{};
    check(create(device, &info, nullptr, &result));
    return result;
  }
  void queryAddresses(Geometry &target) const {
    target.addresses.resize(target.handles.size());
    for (size_t i = 0; i < target.handles.size(); ++i) {
      VkAccelerationStructureDeviceAddressInfoKHR info{
          VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR};
      info.accelerationStructure = target.handles[i];
      target.addresses[i] = address(device, &info);
    }
  }
  VkDeviceAddress scratchAddress(const Buffer &buffer) const {
    return aligned(buffer.address(),
                   limits.minAccelerationStructureScratchOffsetAlignment);
  }
  // Bottom-level structures are compacted after their build (copied to their compacted size,
  // typically about half) unless OVR_RAY_COMPACTION=0.
  const bool compaction = [] {
    const char *value = std::getenv("OVR_RAY_COMPACTION");
    return !value || std::strcmp(value, "0") != 0;
  }();
  // Bottom-level builds share one scratch buffer of up to this many bytes, each build of a batch
  // with its own region.
  static constexpr VkDeviceSize scratchBudget = 256ull << 20;
  VkAccelerationStructureBuildGeometryInfoKHR
  buildInfo(VkAccelerationStructureTypeKHR type,
            const VkAccelerationStructureGeometryKHR &description, bool updatable = false) const {
    VkAccelerationStructureBuildGeometryInfoKHR info{
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    info.type = type;
    info.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
    if (compaction && type == VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR)
      info.flags |= VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_COMPACTION_BIT_KHR;
    if (updatable && type == VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR)
      info.flags |= VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_UPDATE_BIT_KHR;
    info.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    info.geometryCount = 1;
    info.pGeometries = &description;
    return info;
  }
  std::shared_ptr<Geometry> prepareGeometry(std::vector<Range> ranges,
                                            VkDeviceAddress vertices,
                                            VkDeviceAddress indices,
                                            uint32_t vertexCount, bool split) {
    if (geometry && geometry->ranges == ranges && geometry->vertices == vertices &&
        geometry->indices == indices && geometry->vertexCount == vertexCount &&
        geometry->split == split)
      return geometry;
    auto next = std::make_shared<Geometry>();
    next->owner = this;
    next->ranges = std::move(ranges);
    next->vertices = vertices;
    next->indices = indices;
    next->vertexCount = vertexCount;
    next->split = split;
    next->indexDigest = uploadedIndices;
    // A re-upload with the previous layout and triangles: refit from its structures if they allow
    // it, else build these to allow it, as the next upload is likely to deform them again. Other
    // indices over the same counts (a remeshed surface) build.
    const bool relaid = refit && retained && retained->recorded &&
                        retained->ranges == next->ranges && retained->vertexCount == vertexCount &&
                        retained->split == split && retained->indexDigest == next->indexDigest;
    next->updatable = relaid;
    if (relaid && retained->updatable) next->refitSource = retained;
    retained.reset();
    std::vector<VkDeviceSize> offsets, storageSizes;
    VkDeviceSize bytes = 0, scratch = 0, batchScratch = 0;
    const VkDeviceSize scratchAlignment =
        std::max<VkDeviceSize>(limits.minAccelerationStructureScratchOffsetAlignment, 1);
    for (const auto range : next->ranges) {
      if (range.count / 3 > limits.maxPrimitiveCount)
        throw std::runtime_error("Ray geometry exceeds device primitive limit");
      VkAccelerationStructureGeometryKHR description{
          VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
      description.geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
      // A blended surface's candidate multiplies its transmittance into the segment
      // (ray_visibility.glsl), so it must be visited once.
      description.flags = VK_GEOMETRY_NO_DUPLICATE_ANY_HIT_INVOCATION_BIT_KHR;
      auto &triangles = description.geometry.triangles;
      triangles.sType =
          VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
      triangles.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT;
      triangles.vertexData.deviceAddress = vertices;
      triangles.vertexStride = split ? 12 : sizeof(Vertex);
      triangles.maxVertex = vertexCount - 1;
      triangles.indexType = VK_INDEX_TYPE_UINT32;
      triangles.indexData.deviceAddress =
          indices + VkDeviceSize(range.first) * 4;
      auto info =
          buildInfo(VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR, description, next->updatable);
      const uint32_t count = range.count / 3;
      VkAccelerationStructureBuildSizesInfoKHR size{
          VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
      sizes(device, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &info,
            &count, &size);
      offsets.push_back(bytes);
      storageSizes.push_back(size.accelerationStructureSize);
      bytes += aligned(size.accelerationStructureSize, 256);
      // Batch consecutive builds while their scratch regions fit the budget (a larger build gets
      // its own). Room for a refit's update too (OVR_RAY_REFIT).
      const VkDeviceSize need =
          aligned(std::max(size.buildScratchSize, next->updatable ? size.updateScratchSize : 0),
                  scratchAlignment);
      if (next->batches.empty() || batchScratch + need > std::max(scratchBudget, need)) {
        next->batches.push_back(next->scratchOffsets.size());
        batchScratch = 0;
      }
      next->scratchOffsets.push_back(batchScratch);
      batchScratch += need;
      scratch = std::max(scratch, batchScratch);
      next->descriptions.push_back(description);
    }
    // One arena avoids one device-memory allocation per draw/mesh.
    if (!next->ranges.empty()) {
      next->handles.reserve(next->ranges.size());
      next->storage =
          buffer(bytes, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR);
      next->scratch = buffer(scratch + scratchAlignment, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
      for (size_t i = 0; i < offsets.size(); ++i)
        next->handles.push_back(
            structure(VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR,
                      *next->storage, offsets[i], storageSizes[i]));
      if (compaction) {
        VkQueryPoolCreateInfo query{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
        query.queryType = VK_QUERY_TYPE_ACCELERATION_STRUCTURE_COMPACTED_SIZE_KHR;
        query.queryCount = uint32_t(next->handles.size());
        check(vkCreateQueryPool(device, &query, nullptr, &next->compactedSizes));
      }
    }
    queryAddresses(*next);
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(
          stderr, "OVR ray-geometry %s structures=%zu storage-bytes=%llu scratch-bytes=%llu\n",
          next->refitSource ? "refit" : "build", next->ranges.size(),
          static_cast<unsigned long long>(bytes), static_cast<unsigned long long>(scratch));
    geometry = next;
    return next;
  }
  // Once the build's submission has completed (the slot that recorded it is prepared again, after
  // its fence), replace the current geometry with a compacted copy, which the next record() fills
  // with copy commands.
  void compact(uint32_t ordinal) {
    const auto built = geometry;
    if (!built || !built->recorded || built->buildSlot != ordinal || !built->compactedSizes ||
        built->compactionRead || built->handles.empty())
      return;
    std::vector<uint64_t> sizes(built->handles.size());
    const VkResult result = vkGetQueryPoolResults(
        device, built->compactedSizes, 0, uint32_t(sizes.size()), sizes.size() * sizeof(uint64_t),
        sizes.data(), sizeof(uint64_t), VK_QUERY_RESULT_64_BIT);
    if (result == VK_NOT_READY) return;
    check(result);
    built->compactionRead = true;
    auto next = std::make_shared<Geometry>();
    next->owner = this;
    next->ranges = built->ranges;
    next->vertices = built->vertices;
    next->indices = built->indices;
    next->vertexCount = built->vertexCount;
    next->split = built->split;
    next->indexDigest = built->indexDigest;
    next->descriptions = built->descriptions;
    next->updatable = built->updatable;
    next->source = built;
    next->copySlot = ordinal;
    std::vector<VkDeviceSize> offsets;
    VkDeviceSize bytes = 0;
    for (const auto size : sizes) {
      offsets.push_back(bytes);
      bytes += aligned(std::max<VkDeviceSize>(size, 1), 256);
    }
    next->storage = buffer(bytes, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR);
    next->handles.reserve(sizes.size());
    for (size_t i = 0; i < sizes.size(); ++i)
      next->handles.push_back(structure(VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR,
                                        *next->storage, offsets[i], sizes[i]));
    queryAddresses(*next);
    if (std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr,
                   "OVR ray-geometry compacted structures=%zu storage-bytes=%llu (from %llu)\n",
                   sizes.size(), static_cast<unsigned long long>(bytes),
                   static_cast<unsigned long long>(built->storage->size));
    geometry = next;
  }
};

RayScene::RayScene(VkPhysicalDevice physical, VkDevice device, uint32_t frames)
    : impl(std::make_unique<Impl>()) {
  auto &p = *impl;
  p.device = device;
#define OVR_RAY_FUNCTION(member, name)                                         \
  p.member = reinterpret_cast<PFN_##name>(vkGetDeviceProcAddr(device, #name)); \
  if (!p.member)                                                               \
  throw std::runtime_error("Missing " #name)
  OVR_RAY_FUNCTION(create, vkCreateAccelerationStructureKHR);
  OVR_RAY_FUNCTION(destroy, vkDestroyAccelerationStructureKHR);
  OVR_RAY_FUNCTION(sizes, vkGetAccelerationStructureBuildSizesKHR);
  OVR_RAY_FUNCTION(address, vkGetAccelerationStructureDeviceAddressKHR);
  OVR_RAY_FUNCTION(build, vkCmdBuildAccelerationStructuresKHR);
  OVR_RAY_FUNCTION(writeProperties, vkCmdWriteAccelerationStructuresPropertiesKHR);
  OVR_RAY_FUNCTION(copy, vkCmdCopyAccelerationStructureKHR);
#undef OVR_RAY_FUNCTION
  vkGetPhysicalDeviceMemoryProperties(physical, &p.memory);
  VkPhysicalDeviceProperties2 properties{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  properties.pNext = &p.limits;
  vkGetPhysicalDeviceProperties2(physical, &properties);
  p.emptyGeometry =
      p.buffer(sizeof(Vertex), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
  std::memset(p.emptyGeometry->mapped, 0, sizeof(Vertex));
  VkDescriptorSetLayoutBinding bindings[]{
      {0, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1,
       (VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT), nullptr},
      {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
       (VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT), nullptr},
      {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
       (VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT), nullptr},
      {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
       (VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT), nullptr}};
  VkDescriptorSetLayoutCreateInfo layout{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  layout.bindingCount = 4;
  layout.pBindings = bindings;
  check(vkCreateDescriptorSetLayout(device, &layout, nullptr, &p.layout));
  VkDescriptorPoolSize sizes[]{
      {VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, frames},
      {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3 * frames}};
  VkDescriptorPoolCreateInfo pool{
      VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.maxSets = frames;
  pool.poolSizeCount = 2;
  pool.pPoolSizes = sizes;
  check(vkCreateDescriptorPool(device, &pool, nullptr, &p.pool));
  for (uint32_t i = 0; i < frames; ++i) {
    auto slot = std::make_unique<Impl::Slot>();
    slot->owner = &p;
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = p.pool;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &p.layout;
    check(vkAllocateDescriptorSets(device, &allocate, &slot->descriptors));
    p.slots.push_back(std::move(slot));
  }
}
RayScene::~RayScene() = default;
VkDescriptorSetLayout RayScene::layout() const { return impl->layout; }
VkDescriptorSet RayScene::descriptors(uint32_t slot) const {
  return impl->slots.at(slot)->descriptors;
}
void RayScene::setGiTraversal(bool enabled) { impl->giTraversal = enabled; }
bool RayScene::giTraversal() const { return impl->giTraversal; }
void RayScene::reset() {
  // The caller waited for the device: the structures may stay for a refit of the next upload.
  if (impl->geometry && impl->refit) impl->retained = impl->geometry;
  // Their own build or compaction has completed, so they no longer need the structures it read.
  // Those are otherwise released only through a frame slot (prepare), and the slots are cleared
  // below: each upload's structures would keep every earlier upload's alive.
  if (impl->retained) {
    impl->retained->refitSource.reset();
    impl->retained->source.reset();
  }
  for (auto &slot : impl->slots) {
    slot->geometry.reset();
    // The geometry and buffers this slot's records were written for can be freed from here on, and
    // a later one can reuse the address or handle: never reuse these records.
    slot->recordGeometry = nullptr;
    slot->versioned = false;
  }
  impl->geometry.reset();
}
bool RayScene::refits() const { return impl->refit; }
void RayScene::uploaded(uint64_t indexDigest) { impl->uploadedIndices = indexDigest; }

void RayScene::invalidateGeometry() {
  if (impl->geometry && impl->refit) impl->retained = impl->geometry;
  impl->geometry.reset();
}

void RayScene::prepare(uint32_t ordinal, VkBuffer vertices, VkBuffer indices,
                       uint32_t vertexCount, uint32_t indexCount, bool split,
                       std::span<const Draw> draws,
                       InstanceView instances,
                       const std::array<float, 4> &origin,
                       std::span<const uint32_t> commonKinds,
                       std::span<const uint8_t> materialBlending,
                       std::span<const uint8_t> materialCoverage) {
  auto &p = *impl;
  auto &slot = *p.slots.at(ordinal);
  // This slot's previous submission has completed (the caller waited for its fence): a compacting
  // copy it recorded no longer needs the structures it copied from.
  if (slot.geometry && slot.geometry->source && slot.geometry->recorded &&
      slot.geometry->copySlot == ordinal)
    slot.geometry->source.reset();
  // Likewise a refit's source, once the slot that recorded the update returns.
  if (slot.geometry && slot.geometry->refitSource && slot.geometry->recorded &&
      slot.geometry->buildSlot == ordinal)
    slot.geometry->refitSource.reset();
  p.compact(ordinal);
  if (!vertices)
    vertices = p.emptyGeometry->handle;
  if (!indices)
    indices = p.emptyGeometry->handle;
  const auto key = [](const Draw &draw) {
    return Impl::DrawKey{draw.firstIndex,    draw.indexCount,    draw.firstInstance,
                         draw.instanceCount, draw.cullBackFaces, draw.frontFaceClockwise};
  };
  if (p.drawKeys.size() != draws.size() ||
      !std::equal(
          draws.begin(), draws.end(), p.drawKeys.begin(),
          [&](const Draw &draw, const Impl::DrawKey &known) { return key(draw) == known; })) {
    ++p.drawSerial;
    p.drawKeys.clear();
    p.drawRanges.clear();
    for (const auto &draw : draws) {
      p.drawKeys.push_back(key(draw));
      if (draw.indexCount) p.drawRanges.push_back({draw.firstIndex, draw.indexCount});
    }
    std::sort(p.drawRanges.begin(), p.drawRanges.end());
    p.drawRanges.erase(std::unique(p.drawRanges.begin(), p.drawRanges.end()), p.drawRanges.end());
    p.drawRange.assign(draws.size(), 0);
    p.instanceDraw.assign(instances.size(), ~0u);
    p.sharedInstances = false;
    for (size_t d = 0; d < draws.size(); ++d) {
      const auto &draw = draws[d];
      if (!draw.indexCount) continue;
      p.drawRange[d] = uint32_t(std::lower_bound(p.drawRanges.begin(), p.drawRanges.end(),
                                                 Range{draw.firstIndex, draw.indexCount}) -
                                p.drawRanges.begin());
      for (uint32_t i = 0; i < draw.instanceCount; ++i) {
        const size_t index = size_t(draw.firstInstance) + i;
        if (index >= p.instanceDraw.size())
          p.sharedInstances = true; // Out of the view: never reuse.
        else if (p.instanceDraw[index] != ~0u)
          p.sharedInstances = true;
        else
          p.instanceDraw[index] = uint32_t(d);
      }
    }
  }
  if (p.instanceDraw.size() != instances.size()) p.sharedInstances = true;
  auto ranges = p.drawRanges;
  auto bufferAddress = [&](VkBuffer buffer) {
    VkBufferDeviceAddressInfo info{
        VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO};
    info.buffer = buffer;
    return vkGetBufferDeviceAddress(p.device, &info);
  };
  slot.geometry = p.prepareGeometry(std::move(ranges), bufferAddress(vertices),
                                    bufferAddress(indices), vertexCount, split);
  // One instance's record for area-shadow rays (not GI traversal), or false when it casts no ray
  // shadow.
  const auto shadowRecord = [&](const Draw &draw, uint32_t at, uint32_t index, uint32_t customIndex,
                                VkAccelerationStructureInstanceKHR &record,
                                Material &material) -> bool {
    const auto &instance = instances.material(index);
    const auto &m = instances.transform(index);
    // Alpha-tested coverage is handled by candidate intersections, and a blended surface attenuates
    // a ray by its transmittance, 1 - alpha x opacity (ray_visibility.glsl). Blended surfaces cast
    // no ray shadow before.
    if (instance.opacity <= 0 || instance.tint[3] <= 0) return false;
    // A non-affine, non-finite or singular transform cannot be traced: skip that instance (it casts
    // no ray shadow) instead of failing the frame, and say so once.
    const auto skip = [&](const char *reason) {
      if (!p.skippedInstanceReported)
        std::fprintf(stderr, "OVR ray visibility skips instances with %s transforms\n", reason);
      p.skippedInstanceReported = true;
    };
    if (m[3] != 0 || m[7] != 0 || m[11] != 0 || m[15] != 1 ||
        !std::all_of(m.begin(), m.end(), [](float v) { return std::isfinite(v); })) {
      skip("non-affine or non-finite");
      return false;
    }
    const double determinant = double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
                               double(m[4]) * (double(m[1]) * m[10] - double(m[2]) * m[9]) +
                               double(m[8]) * (double(m[1]) * m[6] - double(m[2]) * m[5]);
    if (std::all_of(m.begin(), m.begin() + 12, [](float v) { return v == 0; }))
      return false; // An exact point collapse produces no rasterized triangles.
    if (determinant == 0) {
      skip("singular");
      return false;
    }
    record = {};
    for (unsigned row = 0; row < 3; ++row)
      for (unsigned col = 0; col < 4; ++col)
        record.transform.matrix[row][col] = m[col * 4 + row] - (col == 3 ? origin[row] : 0);
    record.instanceCustomIndex = customIndex;
    record.mask = 255;
    record.accelerationStructureReference = slot.geometry->addresses[at];
    if (!draw.cullBackFaces)
      record.flags |= VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
    // Shadow/environment connections travel from receiver to source, the
    // reverse of raster depth captures. Reverse their culling convention
    // too, so both representations retain the same authored blocker side.
    // Ray facing is determined in object space, independent of reflection.
    if (draw.frontFaceClockwise) record.flags |= VK_GEOMETRY_INSTANCE_TRIANGLE_FLIP_FACING_BIT_KHR;
    if (instance.opacityTexture < 0 &&
        (instance.opacityThreshold > 0 ? instance.opacity >= instance.opacityThreshold
                                       : instance.opacity >= .999f && instance.tint[3] >= .999f))
      record.flags |= VK_GEOMETRY_INSTANCE_FORCE_OPAQUE_BIT_KHR;
    material = {draw.firstIndex,  split ? vertexCount * 6 + 3 : 9,
                split ? 5u : 11u, uint32_t(instance.opacityTexture + 1),
                instance.opacity, instance.opacityThreshold,
                instance.tint[3], float(instance.opacityChannel)};
    return true;
  };
  // Change ranges (unless OVR_RAY_CHANGE_RANGES=0): when this slot's records were written for the
  // same geometry, draws, origin and buffers, and the instance view knows which instances changed
  // since, rewrite only those records in place (the slot's previous submission has completed).
  // Moving a few robots then costs a few records, not the 16486 of the robot demo warehouse (1.3 ms
  // of CPU a frame), and an unchanged slot keeps its top-level structure.
  static const bool changeRanges = [] {
    const char *value = std::getenv("OVR_RAY_CHANGE_RANGES");
    return !value || std::strcmp(value, "0") != 0;
  }();
  std::vector<InstanceView::Range> changed;
  bool reused = changeRanges && !p.giTraversal && !slot.recordGi && !p.sharedInstances &&
                slot.versioned && slot.recordGeometry == slot.geometry.get() &&
                slot.recordDraws == p.drawSerial && slot.recordOrigin == origin &&
                slot.recordVertices == vertices && slot.recordIndices == indices &&
                slot.recordVertexCount == vertexCount && slot.recordSplit == split &&
                slot.recordOf.size() == instances.size() && slot.instances && slot.materials &&
                instances.tracked() && instances.changesSince(slot.version, changed);
  if (reused) {
    auto *mappedRecords = static_cast<VkAccelerationStructureInstanceKHR *>(slot.instances->mapped);
    auto *mappedMaterials = static_cast<Material *>(slot.materials->mapped);
    size_t rewritten = 0;
    for (const auto range : changed) {
      for (size_t index = range.first; reused && index < size_t(range.first) + range.count;
           ++index) {
        const uint32_t d = index < p.instanceDraw.size() ? p.instanceDraw[index] : ~0u;
        const uint32_t known = slot.recordOf[index];
        if (d == ~0u) {
          reused = known == 0;
          continue;
        }
        VkAccelerationStructureInstanceKHR record;
        Material material;
        const bool traced = shadowRecord(draws[d], p.drawRange[d], uint32_t(index),
                                         known ? known - 1 : 0u, record, material);
        // An instance that starts or stops casting changes the record layout: write them all.
        if (traced != (known != 0)) {
          reused = false;
          break;
        }
        if (traced) {
          mappedRecords[known - 1] = record;
          mappedMaterials[known - 1] = material;
          ++rewritten;
        }
      }
      if (!reused) break;
    }
    slot.dirty = rewritten > 0 || !slot.built;
  }
  std::vector<VkAccelerationStructureInstanceKHR> records;
  std::vector<Material> materials;
  if (!reused) {
    slot.dirty = true;
    slot.recordOf.assign(p.giTraversal ? 0 : instances.size(), 0);
    for (size_t d = 0; d < draws.size(); ++d) {
      const auto &draw = draws[d];
      if (!draw.indexCount) continue;
      const uint32_t at = p.drawRange[d];
      const auto blas = slot.geometry->addresses[at];
      if (p.giTraversal) {
        if (uint64_t(at) >= (uint64_t(1) << 20))
          throw std::runtime_error("GI ray scene exceeds range limit");
        for (uint32_t i = 0; i < draw.instanceCount; ++i) {
          const uint32_t index = draw.firstInstance + i;
          const auto &m = instances.transform(index);
          if (m[3] != 0 || m[7] != 0 || m[11] != 0 || m[15] != 1 ||
              !std::all_of(m.begin(), m.end(), [](float v) { return std::isfinite(v); }))
            continue; // The software connection test keeps its own fallback.
          const double determinant = double(m[0]) * (double(m[5]) * m[10] - double(m[6]) * m[9]) -
                                     double(m[4]) * (double(m[1]) * m[10] - double(m[2]) * m[9]) +
                                     double(m[8]) * (double(m[1]) * m[6] - double(m[2]) * m[5]);
          if (determinant == 0 || index >= 0x1000000) continue;
          if (records.size() >= std::min<uint64_t>(p.limits.maxInstanceCount, 0x1000000))
            throw std::runtime_error("GI ray scene exceeds instance limit");
          VkAccelerationStructureInstanceKHR record{};
          for (unsigned row = 0; row < 3; ++row)
            for (unsigned col = 0; col < 4; ++col)
              record.transform.matrix[row][col] = m[col * 4 + row] - (col == 3 ? origin[row] : 0);
          const uint32_t flags = uint32_t(draw.cullBackFaces) |
                                 (uint32_t(draw.frontFaceClockwise) << 1) |
                                 ((!commonKinds.empty() && commonKinds[index]) ? 4u : 0u) |
                                 ((!materialBlending.empty() && materialBlending[index]) ? 8u : 0u);
          record.instanceCustomIndex = index;
          record.mask = 255;
          record.instanceShaderBindingTableRecordOffset = uint32_t(at) << 4 | flags;
          record.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
          // Commit hits without the candidate test where swSurfaceCovered is
          // provably true: constant coverage (no opacity texture; a common
          // record certified opacity 1 with no expression) that passes its
          // cutoff and saturates, on a draw the software test does not cull.
          {
            const auto &material = instances.material(index);
            const bool common = (flags & 4u) != 0;
            const bool constant =
                common ? (index < materialCoverage.size() && !materialCoverage[index])
                       : material.opacityTexture < 0;
            const float coverage = material.opacity;
            const float threshold = material.opacityThreshold, alpha = material.tint[3];
            if (constant && !draw.cullBackFaces && alpha > 0 && coverage > 0 &&
                (threshold <= 0 || coverage >= threshold) &&
                (threshold > 0 || alpha * coverage >= 1))
              record.flags |= VK_GEOMETRY_INSTANCE_FORCE_OPAQUE_BIT_KHR;
          }
          record.accelerationStructureReference = blas;
          records.push_back(record);
        }
        continue;
      }
      for (uint32_t i = 0; i < draw.instanceCount; ++i) {
        const uint32_t index = draw.firstInstance + i;
        if (records.size() >= std::min<uint64_t>(p.limits.maxInstanceCount, 0x1000000))
          throw std::runtime_error("Ray visibility exceeds instance limit");
        VkAccelerationStructureInstanceKHR record;
        Material material;
        if (!shadowRecord(draw, at, index, uint32_t(records.size()), record, material)) continue;
        if (index < slot.recordOf.size()) slot.recordOf[index] = uint32_t(records.size()) + 1;
        records.push_back(record);
        materials.push_back(material);
      }
    }
    if (p.giTraversal) {
      materials.clear();
      for (const auto &range : slot.geometry->ranges)
        materials.push_back(
            {range.first, split ? vertexCount * 6 + 3 : 9, split ? 5u : 11u, 0, 0, 0, 0, 0});
    }
    slot.count = uint32_t(records.size());
  }
  slot.recordGeometry = slot.geometry.get();
  slot.recordDraws = p.drawSerial;
  slot.recordOrigin = origin;
  slot.recordVertices = vertices;
  slot.recordIndices = indices;
  slot.recordVertexCount = vertexCount;
  slot.recordSplit = split;
  slot.recordGi = p.giTraversal;
  slot.versioned = instances.tracked();
  if (slot.versioned) slot.version = instances.version();
  if (!reused) {
    const auto instanceBytes =
        std::max<size_t>(1, records.size()) * sizeof(VkAccelerationStructureInstanceKHR);
    const auto materialBytes = std::max<size_t>(1, materials.size()) * sizeof(Material);
    if (!slot.instances || slot.instances->size < instanceBytes)
      slot.instances =
          p.buffer(instanceBytes,
                   VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR, true);
    if (!slot.materials || slot.materials->size < materialBytes)
      slot.materials = p.buffer(materialBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    slot.materialBytes = materialBytes;
    if (!records.empty()) {
      std::memcpy(slot.instances->mapped, records.data(), records.size() * sizeof(records[0]));
      std::memcpy(slot.materials->mapped, materials.data(), materials.size() * sizeof(Material));
    }
  }
  const auto materialBytes = slot.materialBytes;
  VkAccelerationStructureGeometryKHR description{
      VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
  description.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
  description.geometry.instances.sType =
      VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
  description.geometry.instances.data.deviceAddress = slot.instances->address();
  auto info = p.buildInfo(VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR, description);
  VkAccelerationStructureBuildSizesInfoKHR size{
      VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
  p.sizes(p.device, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &info,
          &slot.count, &size);
  if (!slot.handle || !slot.storage ||
      slot.storage->size < size.accelerationStructureSize) {
    if (slot.handle)
      p.destroy(p.device, slot.handle, nullptr);
    slot.handle = {};
    slot.storage =
        p.buffer(size.accelerationStructureSize,
                 VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR);
    slot.handle = p.structure(VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR,
                              *slot.storage, 0, size.accelerationStructureSize);
  }
  const auto scratchBytes =
      size.buildScratchSize +
      p.limits.minAccelerationStructureScratchOffsetAlignment;
  if (!slot.scratch || slot.scratch->size < scratchBytes)
    slot.scratch = p.buffer(scratchBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
  VkWriteDescriptorSetAccelerationStructureKHR acceleration{
      VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR};
  acceleration.accelerationStructureCount = 1;
  acceleration.pAccelerationStructures = &slot.handle;
  VkDescriptorBufferInfo buffers[]{
      {vertices, 0, VkDeviceSize(std::max(1u, vertexCount)) * sizeof(Vertex)},
      {indices, 0, VkDeviceSize(std::max(1u, indexCount)) * 4},
      {slot.materials->handle, 0, materialBytes}};
  VkWriteDescriptorSet writes[4]{};
  for (uint32_t i = 0; i < 4; ++i) {
    writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[i].dstSet = slot.descriptors;
    writes[i].dstBinding = i;
    writes[i].descriptorCount = 1;
    writes[i].descriptorType =
        i ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER
          : VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;
    writes[i].pNext = i ? nullptr : &acceleration;
    writes[i].pBufferInfo = i ? &buffers[i - 1] : nullptr;
  }
  vkUpdateDescriptorSets(p.device, 4, writes, 0, nullptr);
}

void RayScene::record(VkCommandBuffer cmd, uint32_t ordinal) {
  auto &p = *impl;
  auto &slot = *p.slots.at(ordinal);
  auto &geometry = *slot.geometry;
  const auto structuresWritten = [&] {
    // Builds, copies and property queries all execute in the build stage (without
    // ray_tracing_maintenance1).
    barrier(cmd, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
            VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR,
            VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
            VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR |
                VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR);
  };
  if (!geometry.recorded && geometry.source) {
    // Compaction: copy each built structure to its compacted size. Copies are independent: no
    // barriers between.
    for (size_t i = 0; i < geometry.handles.size(); ++i) {
      VkCopyAccelerationStructureInfoKHR info{
          VK_STRUCTURE_TYPE_COPY_ACCELERATION_STRUCTURE_INFO_KHR};
      info.src = geometry.source->handles[i];
      info.dst = geometry.handles[i];
      info.mode = VK_COPY_ACCELERATION_STRUCTURE_MODE_COMPACT_KHR;
      p.copy(cmd, &info);
    }
    structuresWritten();
  } else if (!geometry.recorded) {
    geometry.buildSlot = ordinal;
    if (geometry.compactedSizes)
      vkCmdResetQueryPool(cmd, geometry.compactedSizes, 0, uint32_t(geometry.handles.size()));
    // One build command per batch (each build has its own scratch region); a barrier before the
    // next batch reuses the scratch. One build and barrier per structure took 541 ms for the robot
    // demo warehouse's 2057.
    for (size_t batch = 0; batch < geometry.batches.size(); ++batch) {
      const size_t first = geometry.batches[batch], end = batch + 1 < geometry.batches.size()
                                                              ? geometry.batches[batch + 1]
                                                              : geometry.handles.size();
      std::vector<VkAccelerationStructureBuildGeometryInfoKHR> infos;
      std::vector<VkAccelerationStructureBuildRangeInfoKHR> ranges;
      std::vector<const VkAccelerationStructureBuildRangeInfoKHR *> pointers;
      infos.reserve(end - first);
      ranges.reserve(end - first);
      const VkDeviceAddress scratch = p.scratchAddress(*geometry.scratch);
      for (size_t i = first; i < end; ++i) {
        auto info = p.buildInfo(VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR,
                                geometry.descriptions[i], geometry.updatable);
        info.dstAccelerationStructure = geometry.handles[i];
        info.scratchData.deviceAddress = scratch + geometry.scratchOffsets[i];
        if (geometry.refitSource) {
          // The scratch regions were sized for an update too (prepareGeometry).
          info.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_UPDATE_KHR;
          info.srcAccelerationStructure = geometry.refitSource->handles[i];
        }
        infos.push_back(info);
        ranges.push_back({geometry.ranges[i].count / 3, 0, 0, 0});
      }
      for (size_t i = 0; i < ranges.size(); ++i) {
        infos[i].pGeometries = &geometry.descriptions[first + i];
        pointers.push_back(&ranges[i]);
      }
      p.build(cmd, uint32_t(infos.size()), infos.data(), pointers.data());
      structuresWritten();
    }
    if (geometry.compactedSizes)
      p.writeProperties(cmd, uint32_t(geometry.handles.size()), geometry.handles.data(),
                        VK_QUERY_TYPE_ACCELERATION_STRUCTURE_COMPACTED_SIZE_KHR,
                        geometry.compactedSizes, 0);
  }
  // Unchanged records (change ranges in prepare()) keep this slot's last submitted top-level
  // structure.
  if (!slot.dirty && slot.built) return;
  slot.built = false;
  VkAccelerationStructureGeometryKHR description{
      VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
  description.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
  description.geometry.instances.sType =
      VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
  description.geometry.instances.data.deviceAddress = slot.instances->address();
  auto info = p.buildInfo(VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR, description);
  info.dstAccelerationStructure = slot.handle;
  info.scratchData.deviceAddress = p.scratchAddress(*slot.scratch);
  VkAccelerationStructureBuildRangeInfoKHR range{slot.count, 0, 0, 0};
  const auto *pointer = &range;
  p.build(cmd, 1, &info, &pointer);
  barrier(cmd, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
          VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR);
}
void RayScene::submitted(uint32_t ordinal) {
  auto &slot = *impl->slots.at(ordinal);
  slot.geometry->recorded = true;
  slot.built = true;
}
} // namespace ovr::detail
