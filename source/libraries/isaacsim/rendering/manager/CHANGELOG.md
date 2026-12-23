# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `make_renderer()` creates a `Renderer` from a `RendererConfig`. It renders OVStage products at a fixed rate, or,
  when attached with `reactive=True`, when the participants named in `trigger_producers` publish data. Use
  `StageRenderer.render()` for applications that step the stage directly.
- Set `RendererConfig.provider_config` to select an OpenGL, Vulkan, RTX or custom OVRTX-compatible library.
  You can update settings of the same type while the renderer runs.
- Register, enable, suspend or remove products at runtime with `set_product_enabled()` and the related methods.
  Newly registered products start disabled. Each product retains its own frames and output errors, even when
  products share a RenderVar.
- Choose CPU or CUDA frames with `RendererConfig.device`, and Linux DMA-BUF presentation with
  `RendererConfig.gpu_presentation` or `set_product_gpu_presentation()`. Set `cpu_readback=False` to skip host
  pixels for natively presented outputs. Linux CUDA frames can arrive before GPU work finishes. C++ callers must
  call `isaacsim::common::array::acquireRead()` before reading raw pointers.
- Use `request_pick()` and `read_pick()` to identify scene objects. Supported renderers can outline selections
  without editing the stage.
- In a joined simulation, the renderer reads physics body transforms from the host. Use
  `RendererConfig.inputs` to request additional attributes.
