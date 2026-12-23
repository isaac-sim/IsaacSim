# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `ProviderConfig` identifies an OVRTX-compatible renderer library, applies its settings and reports whether
  it supports selection outlines.
- The `isaacsim.rendering.dma_buf_output.v1` extension lets renderer libraries share RGBA8 images through
  Linux DMA-BUF and copy pixels to host memory on request.
