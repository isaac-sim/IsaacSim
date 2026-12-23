# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- C++ renderers can use `Completion` and `DeferredImage` to publish images before GPU work finishes.
  `DmaBufImage` manages the lifetime of Linux DMA-BUF images.
