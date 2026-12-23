# Changelog

## [Unreleased]

## [7.0.0a2] - 2026-12-21

### Added

- `SimulationServer.start(simulation, context, config)` serves an existing simulation over the
  OV Sim World State protocol. The context must serve the same run or startup fails before the
  server starts listening. List at least one listener, such as a `GrpcListener` of
  `isaacsim.transport.grpc`, in `SimulationServerConfig.listeners`.
- Clients can read and write host data, request published values at a specific step and read several
  attributes with different row lengths. The host queues engine commands for the next physics step.
- Enable `SimulationServerConfig.accept_control` (C++ `acceptControl`) to let clients play, pause,
  run to a time or stop the simulation. Configure `bind_participant` (C++ `bindParticipant`) to let
  participants in other processes receive activations and submit step results.
