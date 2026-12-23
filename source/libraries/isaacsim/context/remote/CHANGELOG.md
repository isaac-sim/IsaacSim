# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- Use `make_remote_context` to join a simulation served by `SimulationServer`. After `finalize()`,
  data access goes to the host and structural queries use the local OVStage stage. Set
  `stage_free=True` to access host data without creating a local stage.
- Read several attributes together, retrieve publication times and send batches of writes. The host
  queues engine commands for the next physics step, including commands sent while paused.
- `RemoteSimulationControl` can play, pause, run to a time or stop a simulation when the host accepts
  control requests. `RemoteExecutionEndpoint` lets participants run in another process and synchronize
  selected inputs with the host.
