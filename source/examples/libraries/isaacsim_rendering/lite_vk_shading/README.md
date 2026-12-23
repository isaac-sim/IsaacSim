<!--
SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
SPDX-License-Identifier: Apache-2.0
-->

# Change Vulkan Shading While It Renders

This example renders a red cube on a grey ground with the Vulkan raster renderer that implements the OVRTX
C ABI, through the renderer participant of `isaacsim.rendering.manager`. It renders the scene with Vulkan's default
Lit shading without ambient occlusion, switches the running renderer to Diffuse shading, and then returns to Lit with
ambient occlusion enabled. After each change, `main.py` prints how much the rendered image changed.

## Prerequisites

The example needs the `isaacsim-rendering-lite-vk` library, a Vulkan 1.3 driver, and the NVIDIA driver. The
library is available on Linux x86-64, Linux aarch64 and Windows x86-64; source builds on those platforms produce it
unless configured with `-DISAACSIM_BUILD_LITE_VK=OFF`.

## What it shows

- **Renderer settings:** `VkConfig` names the bundled Vulkan provider and its settings. Assigned to
  `RendererConfig.provider_config`, it applies when the renderer is created.
- **Shading:** `ShadingSettings` selects Lit, Diffuse, Flat Diffuse or Unlit shading and switches global illumination,
  shadows and reflections. Diffuse shades base color with direct light only, the fastest lit mode.
- **Ambient occlusion:** `AmbientOcclusionSettings` turns screen-space ambient occlusion on or off and sets its radius,
  bias, intensity and strength.
- **Changing settings while rendering:** `Renderer.set_provider_config` replaces every setting before the next
  frame, without reopening the stage. Settings are immutable, so each change builds a new `VkConfig`.

## Expected output

The example prints the mean color of the Lit frame, how much Diffuse shading changes the image on average, the largest
change turning ambient occlusion on makes in the creases, and `Rendered with three Vulkan configurations.` The
numbers depend on the GPU and driver.
