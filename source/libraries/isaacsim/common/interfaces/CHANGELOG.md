# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `IContext` lets client code use local, remote, USD and physics contexts. `IData`, `IPrim` and `IStage`
  describe the data, prim and stage operations a context supports.
- Use `Query` to reuse prim selections, `read_columns` to select field elements and `read_batch` or
  `write_batch` to access multiple attributes. `read_attributes` returns a table that can hold
  different row lengths. Python `read_typed` returns values, a type name and optional publication times.
- `ISimulation` and `ISimulationControl` expose simulation lifecycle and stepping. Participants receive
  activation times and can tell when to publish output. `Period` and `Cadence` support exact rational timing.
- C++ operations can return `Result` with a value or a failure status. The C++ `StatusError` carries the
  code and details of a failed operation; Python raises `StatusError` from `isaacsim.common.exceptions`.
