// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "source_plan.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <optional>
#include <ovr/detail/immutable_span.h>
#include <ovr/detail/instance_changes.h>
#include <unordered_map>

namespace ovr::detail {
namespace {
constexpr uint32_t absent = UINT32_MAX;
using Candidate = CoverageViewRequests::Candidate;
using Prototype = CoverageCapture::Prototype;
bool sameOwner(const std::shared_ptr<const void> &a,
               const std::shared_ptr<const void> &b) {
  return a.get() == b.get() && !a.owner_before(b) && !b.owner_before(a);
}
std::array<uint32_t, 9> geometryKey(const Draw &d) {
  return {d.firstIndex,
          d.indexCount,
          std::bit_cast<uint32_t>(d.boundsMin[0]),
          std::bit_cast<uint32_t>(d.boundsMin[1]),
          std::bit_cast<uint32_t>(d.boundsMin[2]),
          std::bit_cast<uint32_t>(d.boundsMax[0]),
          std::bit_cast<uint32_t>(d.boundsMax[1]),
          std::bit_cast<uint32_t>(d.boundsMax[2]),
          uint32_t(d.cullBackFaces) | (uint32_t(d.frontFaceClockwise) << 1)};
}
bool sameDraw(const Draw &a, const Draw &b) {
  return geometryKey(a) == geometryKey(b) &&
         a.firstInstance == b.firstInstance &&
         a.instanceCount == b.instanceCount;
}
struct Key {
  std::array<uint32_t, 9> geometry{};
  std::array<uint32_t, instanceMaterialBytes.size / 4> material{};
  MaterialDependencies::Identity common;
  std::array<int32_t, 8> imageIndices{};
  std::array<std::shared_ptr<const void>, 8> images;
  bool operator==(const Key &other) const {
    return geometry == other.geometry && material == other.material &&
           common == other.common &&
           std::equal(images.begin(), images.end(), other.images.begin(),
                      sameOwner);
  }
};
struct KeyHash {
  size_t operator()(const Key &key) const {
    size_t hash = 0;
    const auto add = [&](size_t word) {
      hash ^= word + size_t(0x9e3779b9u) + (hash << 6) + (hash >> 2);
    };
    for (auto word : key.geometry)
      add(word);
    for (auto word : key.material)
      add(word);
    add(std::hash<const void *>{}(key.common.get()));
    for (const auto &image : key.images)
      add(std::hash<const void *>{}(image.get()));
    return hash;
  }
};
bool supported(const Draw &d, uint32_t indices) {
  if (!d.indexCount || d.indexCount % 3 ||
      uint64_t(d.firstIndex) + d.indexCount > indices)
    return false;
  bool extent = false;
  for (unsigned a = 0; a < 3; ++a) {
    if (!std::isfinite(d.boundsMin[a]) || !std::isfinite(d.boundsMax[a]) ||
        d.boundsMin[a] > d.boundsMax[a])
      return false;
    extent |= d.boundsMin[a] < d.boundsMax[a];
  }
  return extent;
}
} // namespace
struct CoverageSourcePlan::Impl {
  Limits limits;
  Statistics statistics;
  bool ready{};
  uint64_t revision{}, geometryRevision{};
  uint32_t indexCount{}, geometryStamp{};
  MaterialModel model{MaterialModel::Unsupported};
  std::shared_ptr<const MaterialDependencies> materials;
  ImmutableSpanIdentity drawIdentity, imageIdentity;
  std::vector<Draw> draws;
  std::vector<std::shared_ptr<const void>> images;
  InstanceView::Version instanceVersion{};
  std::vector<InstanceView::Range> changed;
  std::vector<uint32_t> dirty, instanceHeads, freeSlots;
  struct Link {
    uint32_t draw{}, instanceNext{absent}, previous{absent}, next{absent};
  };
  struct Slot {
    Key key;
    uint32_t head{absent}, generation{};
  };
  struct Edit {
    uint32_t source;
    std::optional<Key> key;
  };
  std::vector<Link> links;
  std::vector<Slot> slots;
  std::vector<Edit> edits;
  std::unordered_map<Key, uint32_t, KeyHash> lookup;
  RetainedRecords<Candidate> candidates;
  RetainedRecords<Prototype> prototypes;
  explicit Impl(Limits value) : limits(value) {}
  void recover() {
    // An interrupted preparation may have changed host membership arrays.
    // Submitted GPU snapshots are independently owned. Discard host grouping
    // and advance geometryStamp on the next full build before reusing IDs.
    lookup.clear();
    slots.clear();
    freeSlots.clear();
    links.clear();
    instanceHeads.clear();
    draws.clear();
    edits.clear();
    candidates.replace({});
    prototypes.replace({});
    materials.reset();
    images.clear();
    imageIdentity = {};
    drawIdentity = {};
  }
  std::optional<Key> key(const Draw &draw, uint32_t instance,
                         InstanceView source, const Input &input) {
    if (!supported(draw, input.indexCount))
      return {};
    ++statistics.materialReads;
    const auto &material = source.material(instance);
    Key result;
    result.geometry = geometryKey(draw);
    std::memcpy(result.material.data(),
                reinterpret_cast<const std::byte *>(&material) +
                    instanceMaterialBytes.offset,
                instanceMaterialBytes.size);
    constexpr size_t sort =
        (offsetof(Instance, sortCenter) - instanceMaterialBytes.offset) / 4;
    std::fill_n(result.material.data() + sort, 4,
                0); // Ordering is not captured material content.
    if (input.model == MaterialModel::Common)
      result.common = input.materials->binding(instance);
    const float packed = material.pbr[3];
    if (!std::isfinite(packed) || packed >= float(INT32_MAX) ||
        (packed >= 0 && std::floor(packed) != packed))
      return {};
    result.imageIndices = {
        material.baseTexture,      material.roughnessTexture,
        material.metallicTexture,  material.normalTexture,
        material.occlusionTexture, material.emissiveTexture,
        material.opacityTexture,   packed < 0 ? -1 : int32_t(packed)};
    for (unsigned i = 0; i < result.images.size(); ++i) {
      const auto index = result.imageIndices[i];
      if (index < 0)
        continue;
      if (uint32_t(index) >= input.images.size() || !input.images[index])
        return {};
      result.images[i] = input.images[index];
    }
    return result;
  }
  void release(uint32_t slot) {
    const auto generation = slots[slot].generation;
    lookup.erase(slots[slot].key);
    slots[slot] = {};
    slots[slot].generation = generation;
    freeSlots.push_back(slot);
    auto record = prototypes[slot];
    record.revision[2] = 0;
    record.draw[2] = 0;
    prototypes.update(slot, record);
  }
  void grow(uint32_t count) {
    const auto old = uint32_t(slots.size());
    std::vector<Prototype> expanded(prototypes.begin(), prototypes.end());
    expanded.resize(count);
    freeSlots.reserve(freeSlots.size() + count - old);
    slots.resize(count);
    prototypes.replace(std::move(expanded));
    for (uint32_t i = old; i < count; ++i)
      freeSlots.push_back(i);
  }
  uint32_t acquire(const Key &key) {
    if (auto found = lookup.find(key); found != lookup.end())
      return found->second;
    if (freeSlots.empty() && slots.size() == limits.prototypes)
      return absent;
    if (freeSlots.empty())
      grow(std::min(limits.prototypes,
                    std::max(1u, uint32_t(slots.size()) * 2)));
    const uint32_t index = freeSlots.back();
    freeSlots.pop_back();
    if (slots[index].generation == UINT32_MAX)
      throw std::overflow_error("Coverage source material revision exhausted");
    slots[index].key = key;
    lookup.emplace(key, index);
    Prototype value;
    for (unsigned a = 0; a < 3; ++a) {
      value.minimum[a] = std::bit_cast<float>(key.geometry[a + 2]);
      value.maximum[a] = std::bit_cast<float>(key.geometry[a + 5]);
    }
    value.revision = {geometryStamp, ++slots[index].generation, 1, 0};
    value.draw = {key.geometry[0], key.geometry[1], 0, key.geometry[8]};
    prototypes.update(index, value);
    return index;
  }
  void attach(uint32_t source, uint32_t slot) {
    auto &link = links[source];
    auto &head = slots[slot].head;
    if (head == absent) {
      head = source;
      auto record = prototypes[slot];
      record.draw[2] = candidates[source].instance;
      prototypes.update(slot, record);
    } else {
      link.previous = head;
      link.next = links[head].next;
      links[head].next = source;
      if (link.next != absent)
        links[link.next].previous = source;
    }
  }
  void detach(uint32_t source) {
    const auto slot = candidates[source].prototype;
    if (slot == absent)
      return;
    auto &link = links[source];
    auto &head = slots[slot].head;
    if (link.previous != absent)
      links[link.previous].next = link.next;
    else
      head = link.next;
    if (link.next != absent)
      links[link.next].previous = link.previous;
    link.previous = link.next = absent;
    if (head == absent)
      release(slot);
    else {
      auto record = prototypes[slot];
      record.draw[2] = candidates[head].instance;
      prototypes.update(slot, record);
    }
  }
  void topology(std::span<const Draw> sourceDraws, InstanceView source,
                const Input &input, bool newGeometry) {
    ++statistics.topologyBuilds;
    std::vector<Key> desired;
    std::unordered_map<Key, uint32_t, KeyHash> unique;
    std::vector<Candidate> next;
    std::vector<Link> nextLinks;
    std::vector<uint32_t> heads(source.size(), absent);
    for (uint32_t d = 0; d < sourceDraws.size(); ++d) {
      const auto &draw = sourceDraws[d];
      if (!draw.indexCount)
        continue;
      for (uint32_t j = 0; j < draw.instanceCount; ++j) {
        const uint32_t instance = draw.firstInstance + j;
        Candidate candidate{instance, absent, UINT32_MAX - draw.indexCount, 0};
        if (auto value = key(draw, instance, source, input)) {
          auto found = unique.find(*value);
          if (found != unique.end())
            candidate.prototype = found->second;
          else if (desired.size() < limits.prototypes) {
            candidate.prototype = uint32_t(desired.size());
            unique.emplace(*value, candidate.prototype);
            desired.push_back(std::move(*value));
          }
        }
        nextLinks.push_back({d, heads[instance]});
        heads[instance] = uint32_t(next.size());
        next.push_back(candidate);
      }
    }
    // Mark desired keys before recycling anything, so draw reorder/deletion
    // retains identities for surviving captures, even at a full slot budget.
    for (uint32_t slot = 0; slot < slots.size(); ++slot)
      if (prototypes[slot].revision[2] &&
          (newGeometry || !unique.contains(slots[slot].key)))
        release(slot);
    for (auto &slot : slots)
      slot.head = absent;
    if (desired.size() > slots.size())
      grow(uint32_t(desired.size()));
    std::vector<uint32_t> remap;
    remap.reserve(desired.size());
    for (const auto &value : desired)
      remap.push_back(acquire(value));
    for (auto &candidate : next)
      if (candidate.prototype != absent) {
        candidate.prototype = remap[candidate.prototype];
        candidate.enabled = candidate.prototype != absent;
      }
    candidates.replace(std::move(next));
    links = std::move(nextLinks);
    instanceHeads = std::move(heads);
    for (uint32_t i = 0; i < candidates.size(); ++i)
      if (candidates[i].enabled)
        attach(i, candidates[i].prototype);
    draws.assign(sourceDraws.begin(), sourceDraws.end());
  }
};
CoverageSourcePlan::CoverageSourcePlan(Limits limits)
    : impl_(std::make_unique<Impl>(limits)) {
  if (!limits.candidates || limits.candidates > (1u << 20) ||
      !limits.prototypes || limits.prototypes > (1u << 20))
    throw std::invalid_argument("Invalid coverage source limits");
}
CoverageSourcePlan::~CoverageSourcePlan() = default;
bool CoverageSourcePlan::prepare(std::span<const Draw> draws,
                                 InstanceView instances, const Input &input) {
  auto &p = *impl_;
  p.statistics = {};
  const bool wasReady = p.ready;
  p.ready = false;
  if (!input.geometryRevision)
    throw std::invalid_argument("Coverage source geometry has no revision");
  if (input.model == MaterialModel::Unsupported) {
    p.recover();
    return false;
  }
  if (input.model == MaterialModel::Common &&
      (!input.materials ||
       input.materials->instances().size() != instances.size()))
    throw std::invalid_argument(
        "Coverage common material publication differs from instance table");
  if (instances.size() > (1u << 20) || draws.size() > UINT32_MAX)
    return false;
  if (!wasReady)
    p.recover();
  const bool newGeometry = !wasReady ||
                           input.geometryRevision != p.geometryRevision ||
                           input.indexCount != p.indexCount;
  const bool topology =
      newGeometry || input.model != p.model ||
      p.instanceHeads.size() != instances.size() ||
      draws.size() != p.draws.size() ||
      (!p.drawIdentity.matches(input.drawsOwner, draws) &&
       !std::equal(draws.begin(), draws.end(), p.draws.begin(), sameDraw));
  if (topology) {
    uint64_t count = 0;
    for (const auto &draw : draws) {
      if (uint64_t(draw.firstInstance) + draw.instanceCount > instances.size())
        throw std::invalid_argument(
            "Coverage draw references a missing instance");
      if (draw.indexCount)
        count += draw.instanceCount;
    }
    if (count > p.limits.candidates)
      return false;
    if (newGeometry) {
      if (p.geometryStamp == UINT32_MAX)
        throw std::overflow_error("Coverage geometry revision exhausted");
      ++p.geometryStamp;
    }
  }
  const auto oldCandidates = p.candidates.version();
  const auto oldPrototypes = p.prototypes.version();
  const bool sameImages =
      p.imageIdentity.matches(input.imagesOwner, input.images) ||
      (input.images.size() == p.images.size() &&
       std::equal(input.images.begin(), input.images.end(), p.images.begin(),
                  sameOwner));
  if (topology)
    p.topology(draws, instances, input, newGeometry);
  else {
    p.dirty.clear();
    const auto mark = [&](uint32_t i) {
      if (p.instanceHeads[i] != absent)
        p.dirty.push_back(i);
    };
    if (instances.changesSince(p.instanceVersion, p.changed,
                               instanceMaterialBytes)) {
      for (auto range : p.changed)
        for (size_t i = range.first; i < range.first + range.count; ++i)
          mark(uint32_t(i));
    } else
      for (uint32_t i = 0; i < instances.size(); ++i)
        mark(i);
    if (input.model == MaterialModel::Common && input.materials != p.materials)
      for (uint32_t i = 0; i < instances.size(); ++i)
        if (p.instanceHeads[i] != absent) {
          ++p.statistics.bindingChecks;
          if (input.materials->binding(i) != p.materials->binding(i))
            mark(i);
        }
    if (!sameImages) {
      for (uint32_t slot = 0; slot < p.slots.size(); ++slot) {
        const auto &source = p.slots[slot];
        if (source.head == absent)
          continue;
        bool changed = false;
        for (unsigned j = 0; j < source.key.images.size(); ++j) {
          const auto index = source.key.imageIndices[j];
          changed |= index >= 0 &&
                     (uint32_t(index) >= input.images.size() ||
                      !sameOwner(source.key.images[j], input.images[index]));
        }
        if (changed)
          for (auto member = source.head; member != absent;
               member = p.links[member].next)
            mark(p.candidates[member].instance);
      }
      // Disabled candidates may become usable when a formerly absent image is
      // published. Only a texture publication needs this bounded fallback scan.
      for (uint32_t i = 0; i < p.candidates.size(); ++i)
        if (!p.candidates[i].enabled)
          mark(p.candidates[i].instance);
    }
    std::sort(p.dirty.begin(), p.dirty.end());
    p.dirty.erase(std::unique(p.dirty.begin(), p.dirty.end()), p.dirty.end());
    p.edits.clear();
    for (auto instance : p.dirty)
      for (auto source = p.instanceHeads[instance]; source != absent;
           source = p.links[source].instanceNext) {
        const auto candidate = p.candidates[source];
        auto key =
            p.key(p.draws[p.links[source].draw], instance, instances, input);
        if (candidate.prototype != absent && key &&
            p.slots[candidate.prototype].key == *key)
          continue;
        p.edits.push_back({source, std::move(key)});
      }
    // Release all affected memberships first. Replacing a shared binding at a
    // full slot budget must not defer earlier users merely because later users
    // still temporarily retain the old binding.
    for (const auto &edit : p.edits)
      p.detach(edit.source);
    for (const auto &edit : p.edits) {
      auto candidate = p.candidates[edit.source];
      candidate.prototype = edit.key ? p.acquire(*edit.key) : absent;
      candidate.enabled = candidate.prototype != absent;
      p.candidates.update(edit.source, candidate);
      if (candidate.enabled)
        p.attach(edit.source, candidate.prototype);
    }
    p.edits.clear(); // Reuse allocation, without retaining old material/image
                     // owners.
  }
  if (p.candidates.version() != oldCandidates ||
      p.prototypes.version() != oldPrototypes || !wasReady) {
    if (p.revision == UINT64_MAX)
      throw std::overflow_error("Coverage source plan revision exhausted");
    ++p.revision;
  }
  p.geometryRevision = input.geometryRevision;
  p.indexCount = input.indexCount;
  p.model = input.model;
  p.materials = input.materials;
  if (!sameImages)
    p.images.assign(input.images.begin(), input.images.end());
  p.imageIdentity.remember(input.imagesOwner, input.images);
  p.drawIdentity.remember(input.drawsOwner, draws);
  p.instanceVersion = instances.version();
  p.ready = true;
  return true;
}
bool CoverageSourcePlan::ready() const { return impl_->ready; }
uint64_t CoverageSourcePlan::revision() const { return impl_->revision; }
CoverageSourcePlan::Statistics CoverageSourcePlan::statistics() const {
  return impl_->statistics;
}
const RetainedRecords<Candidate> &CoverageSourcePlan::candidates() const {
  if (!ready())
    throw std::logic_error("Coverage source plan is not ready");
  return impl_->candidates;
}
const RetainedRecords<Prototype> &CoverageSourcePlan::prototypes() const {
  if (!ready())
    throw std::logic_error("Coverage source plan is not ready");
  return impl_->prototypes;
}
void CoverageSourcePlan::forEachCandidate(uint32_t prototype,
    const std::function<void(uint32_t)> &visit) const {
  if (!ready()) throw std::logic_error("Coverage source plan is not ready");
  for (auto i = impl_->slots.at(prototype).head; i != absent; i = impl_->links[i].next)
    visit(i);
}
} // namespace ovr::detail
