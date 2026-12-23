// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "area_shadow_temporal.h"
#include "area_visibility_cache.h"
#include "diffuse_irradiance_field.h"
#include "material_programs.h"
#include <optional>
#include <ovr/backend.h>
#include <ovr/geometry_regional_lod.h>
#include <ovr/host_byte_storage.h>
#include <ovr/detail/texture_reuse.h>
#include <ovr/interop/dma_buf.h>
#include <ovr/interop/opaque_fd.h>

namespace ovr {
// Owning diagnostic snapshot; no borrowed Vulkan handles or pNext chains.
struct VulkanDeviceInfo {
  uint32_t vendorId{}, deviceId{}, deviceType{}, apiVersion{}, driverVersion{};
  std::string deviceName, driverName, driverInfo, deviceUuid;
  uint32_t enumeratedDeviceCount{};
  uint32_t queueFamily{}, timestampValidBits{}, sampledTextureCapacity{};
  bool timestampQueriesEnabled{};
};
class VulkanBackend final : public RenderBackend,
                            public HostByteStorage,
                            public OpaqueFdRenderer,
                            public detail::MaterialProgramBackend,
                            public detail::TextureReuseBackend {
public:
  // Normal SceneProbes options select HDR and complete GI through the common
  // factory. These auxiliary arguments retain native diagnostic overrides.
  // Sampled-lobe diagnostics are not a runtime quality preset: reconstruction
  // and bounded fresh work must be qualified before public integration.
  // Retained area visibility is also private until moving-scene convergence,
  // material-lobe weighting and complete frame cost are qualified.
  explicit VulkanBackend(
      const RendererOptions &, bool linearSceneColor = false,
      bool finalHdrDisplay = false, bool screenReflections = false,
      std::optional<detail::DiffuseIrradianceOptions> diffuseIrradiance = {},
      uint32_t stochasticReflectionSamples = 0,
      std::optional<detail::AreaVisibilityOptions> areaVisibility = {},
      std::optional<geometry::RegionalLodOptions> regionalPreparation = {});
  ~VulkanBackend() override;
  VulkanDeviceInfo diagnosticDeviceInfo() const;
  BackendKind kind() const noexcept override { return BackendKind::Vulkan; }
  BackendCapabilities capabilities() const noexcept override;
  std::shared_ptr<ImmutableByteAllocator> hostByteAllocator() override;
  ExportedColor exportColor(Frame) override;
  // Waits for pending work and replaces outputs; preserves geometry/pipeline.
  // Successful size changes invalidate all frame tokens. Same size is a no-op.
  void resize(uint32_t width, uint32_t height) override;
  void activateView(uint64_t identity, uint32_t width, uint32_t height) override;
  void releaseView(uint64_t identity) override;
  void upload(std::span<const Vertex>, std::span<const uint32_t>) override;
  // Concatenate directly into device buffers through bounded staging storage.
  // Input spans are consumed before returning; no host flattening is needed.
  void uploadChunks(std::span<const GeometryChunk>) override;
  // Replace resident textures in their declared format; input is consumed
  // before returning.
  // Uses supplied mips or generates a full chain. Instance indices address this
  // array.
  void uploadTextures(std::span<const Texture>) override;
  void reserveTextureUploadBytes(size_t) override;
  void
  uploadTexturesWithReuse(std::span<const Texture>,
                          std::span<const uint32_t> previousIndices,
                          detail::TextureCoverageChange coverage =
                              detail::TextureCoverageChange::Unknown) override;
  void uploadLights(std::span<const Light>) override;
  void setLightFieldRegion(const std::array<float, 3> &,
                           const std::array<float, 3> &) override;
  // Native material integration. Programs are prepared independently of data
  // edits. Publishing records captures the prepared library and current texture
  // generation atomically; pending frames retain their previous snapshot.
  // Forward Diffuse/Unlit color and optional authoring/depth coverage. Shared
  // raster Lit also supports forward and visibility-buffer color in its
  // validated modes; advanced material consumers reject until integrated.
  void prepareMaterialPrograms(
      std::span<const detail::MaterialProgramCode>) override;
  void beginMaterialProgramPreparation(
      std::span<const detail::MaterialProgramCode>,
      std::span<const uint8_t> blendingClasses = {}) override;
  bool materialProgramPreparationReady() const noexcept override;
  bool publishPreparedMaterialPrograms() override;
  void discardPreparedMaterialPrograms() override;
  void
  prepareRasterLitForwardProgram(uint32_t,
                                 const detail::MaterialProgramCode &) override;
  bool supportsRasterLitSimple() const noexcept override;
  bool wantsDeferredDiffusePrograms() const noexcept override;
  bool wantsCameraDepthPrograms() const noexcept override;
  bool wantsMultisampleSurfacePrograms() const noexcept override;
  bool deferredOpacityPipelineReady() const noexcept override;
  bool supportsProvisionalMaterialShading() const noexcept override;
  void setMaterialRecords(const detail::MaterialRecordInput &) override;
  // Fixed records use the ordinary renderer and do not require shader classes.
  // shaderClasses contains OVR_MATERIAL_INSTANCE_* kinds for this entry.
  bool supportsCommonMaterialRecords() const noexcept override;
  void setCommonMaterialRecords(const detail::MaterialRecordInput &) override;
  void clearMaterialRecords() override;
  // Empty instances use one identity transform. Empty draws render the entire
  // index buffer with every instance. Draw indices address the shared vertex
  // buffer; firstInstance selects a slice of this frame's transform array.
  // Input spans are consumed before returning; callers may immediately reuse
  // them.
  Frame submit(const FrameRequest &) override;
  std::vector<SelectionHit> select(const SelectionRequest &) override;
  DepthCapture captureDepth(const DepthCaptureRequest &) override;
  // Transfer this frame's GPU buffer into an immutable, retained snapshot.
  // Consumes GPU capture: subsequent native export/retainColor calls on the
  // same token fail. Host readback and wait remain available.
  ColorBuffer retainColor(Frame) override;
  ColorBuffer retainColorDeferred(Frame) override;
  // Read-only mapped staging data. Valid until this slot is submitted again,
  // output dimensions change, or the renderer is destroyed. No CPU copy.
  FrameView waitView(Frame) override;
  // Native diagnostics: owning linear RGBA pixels at internal render extent.
  // Same slot/token lifetime checks as waitView; no retained interop contract.
  std::vector<std::array<float, 4>> readLinearColor(Frame);
  std::array<uint32_t, 6> readReflectionStatistics(Frame);
  std::array<uint32_t, 16> readAreaVisibilityStatistics(Frame);
  std::array<uint32_t, 5> readAreaVisibilityConnectionStatistics(Frame);
  std::array<uint32_t, 6> readAreaVisibilityRevalidationStatistics(Frame);
  std::array<double, 6> readAreaVisibilityStageMilliseconds(Frame);
  detail::DiffuseIrradianceField::Snapshot readDiffuseIrradiance(Frame);
  detail::DiffuseReceiverCache::Statistics readDiffuseReceiverStatistics(Frame);
  std::array<uint32_t, 4> readDiffuseResolveStatistics(Frame);
  const std::string &deviceName() const override;

private:
  void setMaterialRecordsImpl(const detail::MaterialRecordInput &, bool common);
  void uploadTexturesImpl(std::span<const Texture>,
                          std::span<const uint32_t> previousIndices,
                          detail::TextureCoverageChange coverage);
  struct Impl;
  std::shared_ptr<Impl> impl;
};
std::unique_ptr<RenderBackend> createVulkanBackend(const RendererOptions &);
} // namespace ovr
