// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/instance_view.h>
#include <ovr/detail/record_updates.h>
#include <ovr/scene.h>
#include <array>
#include <cstdint>
#include <memory>
#include <iterator>
#include <stdexcept>
#include <span>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Private, bounded depth-capture work generation. Ordinary Draw/Instance inputs
// remain authoritative. The CPU retains topology and updates changed instance
// metadata; compute consumes the frame's existing instance table and compacts
// visible draws without visibility readback or a second instance upload.
// Records sharing an index range are grouped: each view receives one instanced
// indirect command per group with visible records, not one command per record.
class CaptureWork {
public:
  static constexpr uint32_t maxViews = 256;
  enum class Mode { Environment, ShadowAtlas };
  enum class Partition : uint32_t { All, Static, Dynamic };
  struct Batch {
    uint32_t firstView{}, viewCount{}, firstRecord{}, recordCount{};
    bool operator==(const Batch&) const = default;
  };
  class BatchRange {
  public:
    BatchRange() = default;
    size_t size() const;
    bool empty() const { return size()==0; }
    Batch operator[](size_t) const;
    struct Iterator {
      using value_type=Batch;
      using difference_type=std::ptrdiff_t;
      using iterator_category=std::forward_iterator_tag;
      const BatchRange* range{};
      size_t index{};
      Batch operator*() const { return (*range)[index]; }
      Iterator& operator++() { ++index; return *this; }
      Iterator operator++(int) { auto old=*this; ++*this; return old; }
      bool operator==(const Iterator&) const = default;
    };
    Iterator begin() const { return {this,0}; }
    Iterator end() const { return {this,size()}; }
  private:
    friend class CaptureWork;
    BatchRange(uint32_t records,uint32_t views,uint32_t recordLimit,uint32_t commandLimit)
        : records_(records),views_(views),recordLimit_(recordLimit),commandLimit_(commandLimit) {}
    uint32_t records_{},views_{},recordLimit_{1},commandLimit_{1};
  };
  struct CommandBuffers {
    // lists holds each view's compact record row: recordCount entries per
    // batch view. A command's firstInstance indexes this buffer directly.
    VkDescriptorBufferInfo commands{}, counts{}, lists{};
    Batch batch{};
    uint32_t firstGroup{}, groupCount{};
  };
  struct MaterialGraphics {
    VkDevice device{};
    VkPipelineLayout layout{};
    VkPipeline normal{}, reversed{};
    explicit MaterialGraphics(VkDevice value) : device(value) {}
    ~MaterialGraphics();
    MaterialGraphics(const MaterialGraphics &) = delete;
    MaterialGraphics &operator=(const MaterialGraphics &) = delete;
  };
  CaptureWork(VkPhysicalDevice, VkDevice, VkDescriptorSetLayout textures, bool splitVertices,
              Mode = Mode::Environment, bool dependencies = false,
              VkPipelineCache = VK_NULL_HANDLE,
              VkDeviceSize commandBudgetBytes = 32u*1024*1024);
  ~CaptureWork();
  CaptureWork(const CaptureWork &) = delete;
  CaptureWork &operator=(const CaptureWork &) = delete;
  // False requests the ordinary CPU capture path (non-affine transforms or
  // requests exceeding device/temporary-storage limits). Slot must be retired.
  // Optional identities for the next prepare() only: an immutable owner of
  // the draws' contents (FrameRequest::drawsIdentity) and a monotonic
  // revision of `dynamic` (ShadowScene::revision). With them an unchanged
  // frame skips its full-scene draw count, draw comparison and motion-class
  // comparison (~17 ms a frame on DSX: 925k draws, 1.4M instances).
  void hintInputs(std::shared_ptr<const void> draws, uint64_t dynamicRevision) {
    hintDraws_=std::move(draws); hintDynamic_=dynamicRevision;
  }
  bool prepare(unsigned slot, std::span<const Draw>, InstanceView,
               std::span<const RecordUpdates<Instance>::Range>, const std::vector<bool> &dynamic,
               VkBuffer instances, std::span<const std::array<float,16>> matrices,
               const std::array<float,4> &origin, std::span<const VkRect2D> regions,
               uint32_t environmentExtent = 0,
               std::span<const uint8_t> materialBlending = {},
               bool commonMaterials = false);
  bool prepare(unsigned slot, std::span<const Draw> draws,
               std::span<const Instance> instances,
               std::span<const RecordUpdates<Instance>::Range> changed,
               const std::vector<bool> &dynamic, VkBuffer instanceBuffer,
               std::span<const std::array<float,16>> matrices,
               const std::array<float,4> &origin, std::span<const VkRect2D> regions,
               uint32_t environmentExtent = 0,
               std::span<const uint8_t> materialBlending = {},
               bool commonMaterials = false) {
    return prepare(slot, draws, InstanceView(instances), changed, dynamic,
                   instanceBuffer, matrices, origin, regions, environmentExtent,
                   materialBlending, commonMaterials);
  }
  size_t renderable(unsigned slot) const { return slots_.at(slot).renderable; }
  size_t moving(unsigned slot) const { return slots_.at(slot).moving; }
  void invalidate(unsigned slot) {
    auto& s = slots_.at(slot); s.valid=false; s.batchRecorded=false;
  }
  // Deterministic record pages, each packing as many views as storage permits.
  // A view is first visited when firstRecord==0; later pages must LOAD its
  // existing image. All views remain one batch when the original layout fits.
  BatchRange batches(unsigned slot) const { return slots_.at(slot).batches; }
  // Diagnostic inspection only; caller orders any copies before arena reuse.
  CommandBuffers commandBuffers(unsigned slot) const;
  VkDeviceSize commandStorageBytes(unsigned slot) const { return slots_.at(slot).commandCapacity; }
  // Call outside rendering in batch order, starting at zero for each partition.
  // Draw every wanted view in this batch before the next recordBatch overwrites
  // its commands. GPU barriers order reuse; no host wait or readback is needed.
  void recordBatch(VkCommandBuffer, unsigned slot, Partition, size_t batchIndex);
  // The force mask covers projection, static-image and resource changes.
  // Record snapshots are private GPU data belonging to this fenced atlas slot.
  void prepareDependencies(unsigned slot, std::span<const uint8_t> force,
                           VkImageView staticDepth, VkSampler);
  void recordDependencies(VkCommandBuffer, unsigned slot);
  void recordStatistics(VkCommandBuffer, unsigned slot, uint64_t serial = 0);
  void bindSeed(VkCommandBuffer, unsigned slot);
  void seed(VkCommandBuffer, unsigned slot, uint32_t view);
  // Compatibility entry point for plans containing exactly one batch.
  void record(VkCommandBuffer, unsigned slot, Partition);
  std::unique_ptr<MaterialGraphics> createMaterialGraphics(
      VkDescriptorSetLayout materialSet, std::span<const uint32_t> vertex,
      std::span<const uint32_t> fragment) const;
  void bind(VkCommandBuffer, unsigned slot, VkDescriptorSet textures,
            VkBuffer vertices, VkBuffer indices, size_t vertexCount,
            const MaterialGraphics *material = nullptr);
  void draw(VkCommandBuffer, unsigned slot, uint32_t layer, const std::array<float,16> &matrix,
            const std::array<float,4> &depth = {},
            const MaterialGraphics *material = nullptr);
private:
  struct Buffer { VkBuffer handle{}; VkDeviceMemory memory{}; void *mapped{}; };
  struct Record {
    std::array<float,4> lower{}, upper{};
    // firstIndex, indexCount, instance, cull/winding flags | group << 2
    std::array<uint32_t,4> draw{};
  };
  // Records sharing one index range, contiguous in record order.
  struct Group { uint32_t firstRecord{}, recordCount{}, firstIndex{}, indexCount{}; };
  static constexpr uint32_t maxGroups = 1u << 30;
  struct Header {
    std::array<float,4> origin{};
    std::array<uint32_t,4> info{}; // record count, metadata vec4 offset, view count, winding flip
    std::array<std::array<float,16>,maxViews> matrices{};
    std::array<std::array<uint32_t,4>,maxViews> regions{};
  };
  static_assert(sizeof(Record) == 48 && sizeof(Group) == 16 && sizeof(Header) == 20512);
  struct Slot {
    Buffer input, commands, counts, lists, readback;
    VkDescriptorSet set{}, seedSet{};
    size_t inputCapacity{}, commandCapacity{}, countCapacity{}, listCapacity{}, renderable{}, moving{};
    uint32_t views{}, statisticsBase{UINT32_MAX};
    BatchRange batches;
    Batch currentBatch{};
    uint32_t currentFirstGroup{}, currentGroupCount{};
    size_t nextBatch{};
    Partition recordedPartition{};
    bool batchRecorded{};
    bool valid{}, commonMaterials{};
    // After an allocation failure, skip this many visits with the same scene
    // shape before rebuilding topology and retrying.
    uint32_t allocationBackoff{};
    // Owner of slot.draws' contents when known, with their record counts.
    std::shared_ptr<const void> drawsIdentity;
    size_t identityRecords{}, identityGroups{};
    uint64_t dynamicRevision{};
    size_t failedDraws{}, failedInstances{};
    uint32_t statisticsViews{};
    uint64_t statisticsSerial{};
    bool statisticsPending{};
    std::vector<Draw> draws;
    std::vector<Record> records;
    std::vector<Group> groups;
    std::vector<uint32_t> flags, multiplicity;
    std::vector<uint8_t> materialBlending;
    std::vector<bool> dynamic; // Motion classes the flags were derived from.
  };
  Buffer allocate(VkDeviceSize, VkBufferUsageFlags, bool mapped);
  // Groups overlapping one batch's record range, as {first group, count}.
  std::array<uint32_t,2> batchGroups(const Slot &, const Batch &) const;
  void release(Buffer &);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkPipelineCache cache_{}; // Borrowed; backend cache outlives capture resources.
  VkDescriptorSetLayout textures_{}; // Borrowed, like the pipeline cache.
  std::unique_ptr<MaterialGraphics> commonGraphics_;
  VkDescriptorSetLayout layout_{};
  VkDescriptorSetLayout seedLayout_{};
  VkDescriptorPool pool_{}, seedPool_{};
  VkPipelineLayout pipelineLayout_{};
  VkPipelineLayout seedPipelineLayout_{};
  VkPipeline compute_{}, emit_{}, graphics_{}, reverseGraphics_{};
  VkPipeline snapshot_{}, dependenciesPipeline_{}, seedPipeline_{};
  VkDeviceSize maxRange_{}, commandBudget_{};
  uint32_t maxGroups_{}, maxDraws_{};
  bool split_{};
  bool dependencies_{};
  bool profileDependencies_{};
  bool profileEnvironment_{};
  Mode mode_{};
  std::array<Slot,3> slots_{};
  std::shared_ptr<const void> hintDraws_;
  uint64_t hintDynamic_{};
};
} // namespace ovr::detail
