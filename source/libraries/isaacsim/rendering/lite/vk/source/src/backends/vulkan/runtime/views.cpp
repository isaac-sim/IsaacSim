// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include <cstdlib>
#include "renderer_state.h"

namespace ovr {
namespace {
uint64_t bufferBytes(const Buffer &buffer) {
  return buffer.allocationBytes +
         (buffer.dmaBufImage ? buffer.dmaBufImage->allocationBytes : 0);
}
} // namespace

uint64_t VulkanBackend::Impl::ViewTargets::bytes() const {
  uint64_t result = 0;
  for (const auto *image :
       {&color, &lineColor, &depth, &multisampleColor, &multisampleDepth,
        &aoDepth, &aoNormal, &aoRaw, &aoBlur})
    result += image->allocationBytes;
  for (const auto *buffer :
       {&readback, &depthReadback, &gpuColor, &motionOutput, &motionReadback})
    result += bufferBytes(*buffer);
  return result;
}
uint64_t VulkanBackend::Impl::SavedView::bytes() const {
  uint64_t result = motion.bytes();
  for (const auto &target : targets)
    result += target.bytes();
  return result;
}
VulkanBackend::Impl::SavedView::~SavedView() {
  for (auto &target : targets)
    owner->destroyViewTargets(target);
}
void VulkanBackend::Impl::destroyViewTargets(ViewTargets &target) {
  for (auto *image :
       {&target.color, &target.lineColor, &target.depth,
        &target.multisampleColor, &target.multisampleDepth, &target.aoDepth,
        &target.aoNormal, &target.aoRaw, &target.aoBlur})
    destroy(*image);
  for (auto *buffer :
       {&target.readback, &target.depthReadback, &target.gpuColor,
        &target.motionOutput, &target.motionReadback})
    destroy(*buffer);
}
void VulkanBackend::Impl::waitViewSlots() {
  if (failed)
    throw std::runtime_error("Renderer submission failed");
  // Only ordinary frame submissions reference these attachments. Retained
  // outputs own their separate copy, and depth captures have independent
  // targets.
  for (unsigned index = 0; index < frameCount; ++index) {
    auto &slot = slots[index];
    if (slot.serial) {
      check(vkWaitForFences(device, 1, &slot.fence, VK_TRUE, UINT64_MAX));
      if (packedInstanceUploads)
        packedInstanceUploads->retireUploadSources(index);
    }
  }
  flushGpuTimings();
}
std::unique_ptr<VulkanBackend::Impl::SavedView>
VulkanBackend::Impl::makeView(uint32_t outputW, uint32_t outputH) {
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  if (!outputW || !outputH || outputW > properties.limits.maxImageDimension2D ||
      outputH > properties.limits.maxImageDimension2D)
    throw std::invalid_argument("Invalid output dimensions");
  auto view = std::make_unique<SavedView>(this);
  view->outputWidth = outputW;
  view->outputHeight = outputH;
  const auto oldWidth = width, oldHeight = height;
  width = detail::renderExtent(outputW, scalePercent);
  height = detail::renderExtent(outputH, scalePercent);
  try {
    for (auto &target : view->targets) {
      image(target.color, VK_FORMAT_R8G8B8A8_UNORM,
            (spatialResolve ? VK_IMAGE_USAGE_SAMPLED_BIT : 0) |
                VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                ((adaptiveShadingMode || edgeAaEnabled()) ? VK_IMAGE_USAGE_STORAGE_BIT : 0) |
                VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
            VK_IMAGE_ASPECT_COLOR_BIT);
      image(target.depth, VK_FORMAT_D32_SFLOAT,
            VK_IMAGE_USAGE_SAMPLED_BIT |
                VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
                VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
            VK_IMAGE_ASPECT_DEPTH_BIT);
      multisampleTargets(target.multisampleColor, target.multisampleDepth);
      aoTargets(target.aoDepth, target.aoNormal, target.aoRaw, target.aoBlur,
                false);
    }
  } catch (...) {
    width = oldWidth;
    height = oldHeight;
    throw;
  }
  width = oldWidth;
  height = oldHeight;
  return view;
}
void VulkanBackend::Impl::invalidateViewHistory() {
  visibilitySceneRevision = 0;
  // These screen-space passes are still shared. Never accept another camera's
  // history while their resources are being split into view-local ownership.
  if (surfaceHistory)
    surfaceHistory->invalidate();
  if (diffuseVisibility)
    diffuseVisibility->invalidate();
}
// Callers have retired every slot.
void VulkanBackend::Impl::invalidateViewBindings() {
  for (auto &slot : slots) {
    slot.serial = 0;
    slot.cameraVisibility.reset();
    updateAoDescriptors(slot);
  }
  invalidateViewHistory();
}
// Called after this slot's fence: the targets it holds are idle and may move
// back to their view (or be released when that view was evicted or resized).
void VulkanBackend::Impl::bindViewTargets(uint32_t index) {
  if (slotViewGeneration[index] == activeViewGeneration)
    return;
  const auto active = savedViews.find(activeView);
  if (active == savedViews.end() ||
      active->second->generation != activeViewGeneration)
    throw std::logic_error("Active render view has no retained targets");
  SavedView *owner = nullptr;
  for (auto &[identity, view] : savedViews)
    if (view->generation == slotViewGeneration[index])
      owner = view.get();
  auto &slot = slots[index];
  auto &bound = static_cast<ViewTargets &>(slot);
  ViewTargets outgoing{};
  std::swap(outgoing, bound);
  std::swap(bound, active->second->targets[index]);
  if (owner)
    std::swap(owner->targets[index], outgoing);
  else
    destroyViewTargets(outgoing);
  slotViewGeneration[index] = activeViewGeneration;
  // Tokens for the frame that used the old targets expire with them.
  slot.serial = 0;
  slot.cameraVisibility.reset();
  updateAoDescriptors(slot);
}
void VulkanBackend::Impl::clearViewMotion() {
  motionState.clear();
  for (auto &[identity, view] : savedViews)
    view->motion.clear();
}
void VulkanBackend::Impl::trimViews() {
  if (!savedViewBudget) {
    VkPhysicalDeviceMemoryProperties memory{};
    vkGetPhysicalDeviceMemoryProperties(physical, &memory);
    uint64_t heap = 0;
    for (uint32_t i = 0; i < memory.memoryHeapCount; ++i)
      if (memory.memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT)
        heap = std::max<uint64_t>(heap, memory.memoryHeaps[i].size);
    savedViewBudget = std::max<uint64_t>(256ull << 20, heap / 8);
    if (const char *value = std::getenv("OVR_SAVED_VIEW_BUDGET_MB")) {
      char *end = nullptr;
      const unsigned long long mb = std::strtoull(value, &end, 10);
      if (!*value || *end || !mb)
        throw std::invalid_argument("OVR_SAVED_VIEW_BUDGET_MB must be a positive integer");
      savedViewBudget = uint64_t(mb) << 20;
    }
  }
  if (!savedViewBytesValid || ++savedViewTrims % 64 == 0) {
    savedViewBytes = 0;
    for (const auto &[identity, view] : savedViews)
      savedViewBytes += view->bytes();
    savedViewBytesValid = true;
  }
  uint64_t bytes = savedViewBytes;
  // The memory budget bounds retained views; the count bound only guards
  // pathological product churn. Multi-sensor rigs render many products round
  // robin, and evicting before reuse reallocates every target per activation:
  // a 65-view bound made 256 products cost ~6 ms each (usd-render-harness V1).
  // The active view's record is never evicted; it is the 4097th entry.
  while (bytes > savedViewBudget || savedViews.size() > 4097) {
    auto oldest = savedViews.end();
    for (auto view = savedViews.begin(); view != savedViews.end(); ++view)
      if (view->first != activeView &&
          (oldest == savedViews.end() ||
           view->second->lastUse < oldest->second->lastUse))
        oldest = view;
    if (oldest == savedViews.end())
      break;
    // Targets still held by frame slots are released when those slots rebind.
    bytes -= oldest->second->bytes();
    savedViews.erase(oldest);
  }
  savedViewBytes = bytes;
  outputPoolViews.store(savedViews.size(), std::memory_order_relaxed);
  outputPoolLimitBytes.store(std::max<uint64_t>(outputPoolBudget, savedViewBudget / 4),
                             std::memory_order_relaxed);
}
void VulkanBackend::activateView(uint64_t identity, uint32_t width,
                                 uint32_t height) {
  auto &p = *impl;
  if (identity == p.activeView) {
    resize(width, height);
    return;
  }
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  auto next = p.savedViews.find(identity);
  const bool reuse = next != p.savedViews.end() &&
                     next->second->outputWidth == width &&
                     next->second->outputHeight == height;
  // Allocate before mutating either view; errors preserve the active targets
  // and all previously retained outputs.
  auto incoming =
      reuse ? std::unique_ptr<Impl::SavedView>{} : p.makeView(width, height);
  auto current = p.savedViews.find(p.activeView);
  auto outgoing = current == p.savedViews.end()
                      ? std::make_unique<Impl::SavedView>(&p)
                      : std::unique_ptr<Impl::SavedView>{};
  // Slot targets move lazily: each slot exchanges them after its own fence
  // (bindViewTargets), so switching cameras does not drain the queue. Shared
  // screen-space resources follow the render extent, though, so frames of
  // another extent must retire before the next frame may resize them.
  const bool sameExtent = width == p.outputWidth && height == p.outputHeight;
  if (!sameExtent)
    p.waitViewSlots();
  if (incoming || outgoing)
    p.savedViewBytesValid = false;
  if (outgoing) {
    outgoing->outputWidth = p.outputWidth;
    outgoing->outputHeight = p.outputHeight;
    outgoing->generation = p.activeViewGeneration;
    current = p.savedViews.emplace(p.activeView, std::move(outgoing)).first;
  }
  current->second->lastUse = ++p.viewUseSerial;
  if (incoming) {
    incoming->generation = ++p.viewGenerations;
    if (next != p.savedViews.end())
      next->second = std::move(incoming);
    else
      next = p.savedViews.emplace(identity, std::move(incoming)).first;
  }
  std::swap(p.motionState, current->second->motion);
  std::swap(p.motionState, next->second->motion);
  p.activeView = identity;
  p.activeViewGeneration = next->second->generation;
  p.viewSwitchSerial = p.serial;
  p.outputWidth = width;
  p.outputHeight = height;
  p.width = detail::renderExtent(width, p.scalePercent);
  p.height = detail::renderExtent(height, p.scalePercent);
  if (sameExtent)
    p.invalidateViewHistory();
  else
    p.invalidateViewBindings();
  p.trimViews();
}
void VulkanBackend::releaseView(uint64_t identity) {
  auto &p = *impl;
  if (!identity)
    throw std::invalid_argument("Cannot release the default render view");
  p.savedViewBytesValid = false;
  if (identity != p.activeView) {
    p.savedViews.erase(identity);
    return;
  }
  p.waitViewSlots();
  // Reuse the retired attachments as the default view without allocating a
  // replacement merely to remove a camera. Their history starts fresh. The
  // record keeps its generation, so slots holding its targets stay bound.
  std::unique_ptr<Impl::SavedView> view;
  if (auto active = p.savedViews.find(identity); active != p.savedViews.end()) {
    view = std::move(active->second);
    p.savedViews.erase(active);
  }
  p.savedViews.erase(0);
  if (view)
    p.savedViews.emplace(0, std::move(view));
  p.activeView = 0;
  p.motionState.clear();
  p.invalidateViewBindings();
}
} // namespace ovr
