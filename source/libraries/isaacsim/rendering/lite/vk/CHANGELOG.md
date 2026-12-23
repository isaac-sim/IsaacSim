# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `isaacsim-rendering[lite-vk]` provides a Vulkan renderer for color and depth without CUDA or RTX. Use
  `VkConfig` to select it or `"lite.vk"` to identify the sensor provider.
- `VkConfig` offers lit, diffuse, flat diffuse and unlit shading. You can configure shadows, global
  illumination and reflections. Screen-space ambient occlusion is off by default.
- Vulkan supports UDIM textures, IES light profiles and camera aperture offsets. Set `OVR_TONE_CURVE=none` to
  disable the default ACES tone curve.
- On Linux, compatible devices can present color frames through DMA-BUF without copying pixels to the CPU.
- The renderer requires the Vulkan `fragmentStoresAndAtomics` feature and the OVStage 0.4 runtime. Lights cast
  shadows regardless of `inputs:shadow:enable` unless you set `OVR_LIGHT_SHADOW_ENABLE=usdlux`.
- Loading the provider sets `OVR_INDIRECT_LIGHTING`, `OVR_EDGE_AA`, `OVR_DIFFUSE_SKY_VISIBILITY`,
  `OVR_IES_NORMALIZE`, `OVR_MDL_STATIC_STATE` and `OVR_MDL_URL_MIRROR` in the process environment unless they are
  already set.
