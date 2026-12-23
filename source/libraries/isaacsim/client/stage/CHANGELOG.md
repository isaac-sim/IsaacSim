# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Changed

- `Stage` moved from `isaacsim.foundation.objects` to `isaacsim.client.stage`. Pass an `IContext` to the
  constructor. C++ clients link against `isaacsim::client-stage`.
- Saving and closing a stage, adding references and defining, moving or removing prims now return
  `None` in Python and `void` in C++. Use `type_name` with `add_reference`, and `path` and
  `destination_path` with `move_prim`.
- Units and time codes use double precision. On the USD contexts of `isaacsim.context`, `set_up_axis()`
  accepts only `"Z"` and `set_units()` only 1; other values raise `StatusError` (INVALID_ARGUMENT). Stage
  metadata of an unexpected type also raises `StatusError` (INVALID_ARGUMENT).
