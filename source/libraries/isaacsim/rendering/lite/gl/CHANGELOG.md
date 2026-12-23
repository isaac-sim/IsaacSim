# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `isaacsim-rendering[lite-gl]` provides a standalone OpenGL renderer for color and depth. It runs without
  CUDA or RTX and supports software rendering with Mesa llvmpipe on Linux. Set
  `ISAACSIM_LITE_GL_FORCE_SOFTWARE=1` to use software rendering on a GPU host.
- Use `GlConfig` to select OpenGL and configure ambient occlusion and the ground grid. Use `RENDERER_ID`
  (`"lite.gl"`) to register the OpenGL provider with a sensor participant.
- On Linux, compatible devices can present color frames through DMA-BUF without copying pixels to the CPU.
- The renderer requires the OVStage 0.4 runtime and refuses a stage from an earlier runtime. A stage takes one
  OpenGL renderer at a time. Detach a renderer before you destroy it; destroying an attached renderer fails and
  leaves it usable.

### Changed

- The `OVGL_*` environment variables of the a1 debug viewport are now `ISAACSIM_LITE_GL_*`, for example
  `ISAACSIM_LITE_GL_AO` in place of `OVGL_AO`.
- OpenGL now uses up to 4x multisample anti-aliasing instead of supersampling. The `OVGL_SS` override no longer
  applies and has no replacement.
